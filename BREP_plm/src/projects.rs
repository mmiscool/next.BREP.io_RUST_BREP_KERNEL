//! Projects: shared work with a canvas workspace hosted on the server
//! (owner 2026-12-04).
//!
//! A [`Project`] is "like a folder but stored in the PLM": a name, an owner,
//! members, and links to PLM records. What makes it more than a folder is its
//! **workspace**: a project folder on the server (board, notes, models, views)
//! that `brep-app --workspace` hosts for every member at once, so the
//! people of a project work on one canvas together
//! ([`crate::project_workspaces`], proxied by [`crate::api::projects`]).
//!
//! # Who may do what
//!
//! * **Create**: anyone in the author group. The creator is the owner.
//! * **Read** (the project, its members and links, and the workspace): the
//!   owner, its members, and any administrator. To anyone else a project
//!   answers exactly as one that does not exist (404): its name says nothing.
//! * **Manage** (rename, describe, give to another owner, archive or
//!   un-archive, add, change and remove members, stop the workspace, remove
//!   any link): the owner and any administrator.
//! * **Link**: editors too may add links, and remove the links they added.
//! * **Leave**: a member may remove themselves.
//!
//! In the hosted workspace the owner (and an administrator) joins with the
//! host's **manager** secret, an editor with its **invite** (editor) secret, a
//! viewer with its **viewer** (read-only) secret ([`workspace_secret_role`]).
//!
//! # Links
//!
//! A link holds ids, as a workspace link does, and is checked when it is
//! added: the part, revision, workspace entry or attachment must exist, and a
//! workspace entry must be one the person adding it may read. A link to a
//! part follows its newest revision (drafts included); a revision link is
//! pinned. A link whose target is later removed (a draft revision deleted, an
//! attachment removed) says `missing` rather than failing. Adding the same
//! target twice answers the link already there.
//!
//! # Never deleted
//!
//! A project's workspace folder is its working record, so a project is never
//! deleted: it is **archived**. An archived project leaves the default list,
//! its workspace stops and will not start, and nothing in it changes until an
//! owner or administrator un-archives it. Names stay unique across archived
//! projects too, so un-archiving never collides.
//!
//! Every change goes through [`Db::mutate`] and so is in the audit log
//! (kind `project`); starting and stopping the workspace are recorded
//! explicitly (`workspace-start`, `workspace-stop`).

use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::db::{now, Db, State};
use crate::model::{Project, ProjectLink, ProjectLinkKind, ProjectMember, ProjectRole, Timestamp, User, WorkspaceKind};
use crate::Error;

const MAX_NAME: usize = 120;
const MAX_TEXT: usize = 4000;

/// A project's name, tidied: no control characters, no slashes (it names a
/// folder in people's heads, and in the workspace window's title), 1 to 120
/// characters.
pub fn clean_name(raw: &str) -> Result<String, Error> {
    let name: String = raw.trim().chars().filter(|c| !c.is_control()).collect();
    let name = name.trim().to_string();
    if name.is_empty() {
        return Err(Error::bad_request("a project needs a name"));
    }
    if name.contains(['/', '\\']) {
        return Err(Error::bad_request(format!("'{name}' — a project name cannot contain / or \\")));
    }
    if name.chars().count() > MAX_NAME {
        return Err(Error::bad_request(format!("a project name is at most {MAX_NAME} characters")));
    }
    Ok(name)
}

fn clean_text(raw: &str, what: &str) -> Result<String, Error> {
    let text = raw.trim().to_string();
    if text.chars().count() > MAX_TEXT {
        return Err(Error::bad_request(format!("a project {what} is at most {MAX_TEXT} characters")));
    }
    Ok(text)
}

/// `user`'s role in `project`: an administrator acts as its owner.
pub fn role(project: &Project, user: &User) -> Option<ProjectRole> {
    if user.is_admin() {
        return Some(ProjectRole::Owner);
    }
    project.role_of(&user.id)
}

/// Which of the hosted workspace's secrets a role joins with: `manager`
/// (owner, administrator), `invite` (editor) or `viewer`.
pub fn workspace_secret_role(role: ProjectRole) -> &'static str {
    match role {
        ProjectRole::Owner => "manager",
        ProjectRole::Editor => "invite",
        ProjectRole::Viewer => "viewer",
    }
}

fn find<'a>(state: &'a State, id: &str) -> Result<&'a Project, Error> {
    state.projects.iter().find(|p| p.id == id).ok_or_else(|| Error::not_found("project"))
}

fn find_mut<'a>(state: &'a mut State, id: &str) -> Result<&'a mut Project, Error> {
    state.projects.iter_mut().find(|p| p.id == id).ok_or_else(|| Error::not_found("project"))
}

/// The project, and the caller's role in it; a project the caller may not
/// read is `404`, the same as none.
pub fn readable<'a>(state: &'a State, user: &User, id: &str) -> Result<(&'a Project, ProjectRole), Error> {
    let project = find(state, id)?;
    let role = role(project, user).ok_or_else(|| Error::not_found("project"))?;
    Ok((project, role))
}

fn managed<'a>(state: &'a State, user: &User, id: &str) -> Result<&'a Project, Error> {
    let (project, role) = readable(state, user, id)?;
    if role != ProjectRole::Owner {
        return Err(Error::forbidden(format!("only the owner of '{}' or an administrator may change that", project.name)));
    }
    Ok(project)
}

fn not_archived(project: &Project) -> Result<(), Error> {
    if project.archived {
        return Err(Error::conflict(format!("'{}' is archived: un-archive it first", project.name)));
    }
    Ok(())
}

fn check_unique(state: &State, name: &str, except: &str) -> Result<(), Error> {
    if state.projects.iter().any(|p| p.id != except && p.name.eq_ignore_ascii_case(name)) {
        return Err(Error::conflict(format!("a project named '{name}' already exists (archived projects keep their names)")));
    }
    Ok(())
}

/// A user by id or username.
fn user_by_key<'a>(state: &'a State, key: &str) -> Result<&'a User, Error> {
    let key = key.trim();
    state.user(key).or_else(|| state.user_by_name(key)).ok_or_else(|| Error::not_found("user"))
}

// ===========================================================================
// Views
// ===========================================================================

/// A person as a project page shows them.
#[derive(Debug, Clone, Serialize)]
pub struct Person {
    pub user_id: String,
    pub username: String,
    pub display_name: String,
}

fn person(state: &State, id: &str) -> Person {
    match state.user(id) {
        Some(u) => Person { user_id: u.id.clone(), username: u.username.clone(), display_name: u.display_name.clone() },
        None => Person { user_id: id.to_string(), username: String::new(), display_name: String::new() },
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct MemberView {
    #[serde(flatten)]
    pub person: Person,
    pub role: ProjectRole,
}

/// What a link points at, resolved against the store as it is now.
#[derive(Debug, Clone, Default, Serialize)]
pub struct Target {
    /// What the page shows: the label, else the target's own name.
    pub title: String,
    pub part_id: String,
    pub number: String,
    pub part_name: String,
    /// The revision a part link follows now (its newest), or the pinned one,
    /// or the one an attachment hangs on.
    pub revision_id: String,
    pub revision_label: String,
    /// The store key of that revision's document (`part/<id>/rev/<rev>`).
    pub document_key: String,
    pub entry_id: String,
    /// `folder`, `file` or `link` for a workspace entry.
    pub entry_kind: String,
    pub entry_name: String,
    pub attachment_id: String,
    pub attachment_name: String,
    /// The target is gone (a part, a deleted draft revision, a removed entry
    /// or attachment).
    pub missing: bool,
}

#[derive(Debug, Clone, Serialize)]
pub struct LinkView {
    pub id: String,
    pub kind: ProjectLinkKind,
    pub label: String,
    pub note: String,
    pub added_by: Person,
    pub added_at: Timestamp,
    pub target: Target,
}

#[derive(Debug, Clone, Serialize)]
pub struct ProjectView {
    pub id: String,
    pub name: String,
    pub description: String,
    pub owner: Person,
    pub members: Vec<MemberView>,
    pub links: Vec<LinkView>,
    pub archived: bool,
    pub created_by: Person,
    pub created_at: Timestamp,
    pub modified_at: Timestamp,
    /// The PLM folder the hosted room stores its work in, once made.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub folder: Option<String>,
    /// The part type its models are made as; empty: the server's default.
    pub part_type: String,
    /// The caller's role (`owner` for an administrator).
    pub my_role: ProjectRole,
    pub may_manage: bool,
    pub may_link: bool,
}

/// One row of the projects list.
#[derive(Debug, Clone, Serialize)]
pub struct ProjectRow {
    pub id: String,
    pub name: String,
    pub description: String,
    pub owner: Person,
    pub my_role: ProjectRole,
    pub archived: bool,
    pub members: usize,
    pub links: usize,
    pub modified_at: Timestamp,
}

/// Resolve one link against the store.
pub fn resolve(state: &State, link: &ProjectLink) -> Target {
    let mut t = Target { part_id: link.part_id.clone(), revision_id: link.revision_id.clone(), entry_id: link.entry_id.clone(), attachment_id: link.attachment_id.clone(), ..Target::default() };
    match link.kind {
        ProjectLinkKind::Part | ProjectLinkKind::Revision => match state.part(&link.part_id) {
            None => t.missing = true,
            Some(part) => {
                t.number = part.number.clone();
                t.part_name = part.name.clone();
                let revision = if link.kind == ProjectLinkKind::Revision { part.revision(&link.revision_id) } else { part.latest() };
                match revision {
                    Some(r) => {
                        t.revision_id = r.id.clone();
                        t.revision_label = r.label.clone();
                        t.document_key = r.document_key(&part.id);
                    }
                    None => t.missing = link.kind == ProjectLinkKind::Revision,
                }
                t.title = match link.kind {
                    ProjectLinkKind::Revision => format!("{} rev {}", part.number, t.revision_label),
                    _ => format!("{} {}", part.number, part.name).trim().to_string(),
                };
            }
        },
        ProjectLinkKind::WorkspaceEntry => match state.workspace.get(&link.entry_id) {
            None => t.missing = true,
            Some(e) => {
                t.entry_kind = e.kind.as_str().to_string();
                t.entry_name = e.name.clone();
                t.title = e.name.clone();
            }
        },
        ProjectLinkKind::Attachment => match crate::attach::locate_scoped(state, &link.attachment_id, &link.part_id, &link.revision_id) {
            None => t.missing = true,
            Some(found) => {
                t.number = found.number.clone();
                t.revision_label = found.revision_label.clone();
                t.attachment_name = found.attachment.name.clone();
                t.title = found.attachment.name.clone();
            }
        },
    }
    if !link.label.is_empty() {
        t.title = link.label.clone();
    }
    if t.title.is_empty() {
        t.title = format!("({} no longer exists)", link.kind.as_str().replace('_', " "));
    }
    t
}

fn link_view(state: &State, link: &ProjectLink) -> LinkView {
    LinkView {
        id: link.id.clone(),
        kind: link.kind,
        label: link.label.clone(),
        note: link.note.clone(),
        added_by: person(state, &link.added_by),
        added_at: link.added_at,
        target: resolve(state, link),
    }
}

pub fn view(state: &State, project: &Project, user: &User) -> ProjectView {
    let my_role = role(project, user).unwrap_or(ProjectRole::Viewer);
    let mut members: Vec<MemberView> = project.members.iter().map(|m| MemberView { person: person(state, &m.user), role: m.role }).collect();
    members.sort_by_key(|m| (std::cmp::Reverse(m.role), m.person.username.to_ascii_lowercase()));
    ProjectView {
        id: project.id.clone(),
        name: project.name.clone(),
        description: project.description.clone(),
        owner: person(state, &project.owner),
        members,
        links: project.links.iter().map(|l| link_view(state, l)).collect(),
        archived: project.archived,
        created_by: person(state, &project.created_by),
        created_at: project.created_at,
        modified_at: project.modified_at,
        folder: project.folder.clone(),
        part_type: project.part_type.clone(),
        my_role,
        may_manage: my_role == ProjectRole::Owner,
        may_link: my_role >= ProjectRole::Editor && !project.archived,
    }
}

// ===========================================================================
// Requests
// ===========================================================================

/// A link to add (`POST /api/projects/<id>/links`). `part` is a part id or
/// number; `revision` an id or label; `attachment` and `entry` are ids.
#[derive(Debug, Clone, Default, Deserialize)]
pub struct NewLink {
    pub kind: ProjectLinkKind,
    #[serde(default)]
    pub part: String,
    #[serde(default)]
    pub revision: String,
    #[serde(default)]
    pub entry: String,
    #[serde(default)]
    pub attachment: String,
    #[serde(default)]
    pub label: String,
    #[serde(default)]
    pub note: String,
}

impl Default for ProjectLinkKind {
    fn default() -> Self {
        ProjectLinkKind::Part
    }
}

/// Check a new link against the store and the person adding it; answers the
/// stored target ids `(part, revision, entry, attachment)`.
fn target_of(state: &State, user: &User, ask: &NewLink) -> Result<(String, String, String, String), Error> {
    let part_of = |key: &str| state.part_by_id_or_number(key.trim()).ok_or_else(|| Error::not_found("part"));
    match ask.kind {
        ProjectLinkKind::Part => Ok((part_of(&ask.part)?.id.clone(), String::new(), String::new(), String::new())),
        ProjectLinkKind::Revision => {
            let part = part_of(&ask.part)?;
            if ask.revision.trim().is_empty() {
                return Err(Error::bad_request("a revision link names the revision (its id or label)"));
            }
            let revision = crate::bom::find_revision(part, ask.revision.trim()).ok_or_else(|| Error::not_found("revision"))?;
            Ok((part.id.clone(), revision.id.clone(), String::new(), String::new()))
        }
        ProjectLinkKind::WorkspaceEntry => {
            let entry = crate::workspace::readable(state, user, ask.entry.trim())?;
            Ok((String::new(), String::new(), entry.id.clone(), String::new()))
        }
        ProjectLinkKind::Attachment => {
            let found = crate::attach::locate_scoped(state, ask.attachment.trim(), ask.part.trim(), ask.revision.trim())
                .ok_or_else(|| Error::not_found("attachment"))?;
            Ok((found.part_id, found.revision_id, String::new(), found.attachment.id))
        }
    }
}

impl Db {
    /// The projects `user` may read: theirs, the ones they are a member of,
    /// every one for an administrator. Archived ones only with `archived`.
    /// By name.
    pub fn projects(&self, user: &User, archived: bool) -> Vec<ProjectRow> {
        self.read(|state| {
            let mut rows: Vec<ProjectRow> = state
                .projects
                .iter()
                .filter(|p| archived || !p.archived)
                .filter_map(|p| {
                    let my_role = role(p, user)?;
                    Some(ProjectRow {
                        id: p.id.clone(),
                        name: p.name.clone(),
                        description: p.description.clone(),
                        owner: person(state, &p.owner),
                        my_role,
                        archived: p.archived,
                        members: p.members.len(),
                        links: p.links.len(),
                        modified_at: p.modified_at,
                    })
                })
                .collect();
            rows.sort_by_key(|r| (r.archived, r.name.to_ascii_lowercase()));
            rows
        })
    }

    /// One project as `user` sees it.
    pub fn project(&self, user: &User, id: &str) -> Result<ProjectView, Error> {
        self.read(|state| {
            let (project, _) = readable(state, user, id)?;
            Ok(view(state, project, user))
        })
    }

    /// `user`'s role in project `id` and whether it is archived; `404` for a
    /// project they may not read.
    pub fn project_access(&self, user: &User, id: &str) -> Result<(ProjectRole, bool), Error> {
        self.read(|state| readable(state, user, id).map(|(p, role)| (role, p.archived)))
    }

    /// Make a project; `user` (in the author group) owns it.
    pub fn create_project(&self, user: &User, name: &str, description: &str) -> Result<ProjectView, Error> {
        if !user.can_author() {
            return Err(Error::forbidden("making a project needs the author group"));
        }
        let name = clean_name(name)?;
        let description = clean_text(description, "description")?;
        let user = user.clone();
        self.mutate(move |state| {
            check_unique(state, &name, "")?;
            let at = now();
            let project = Project {
                id: crate::auth::new_id(),
                name,
                description,
                owner: user.id.clone(),
                members: Vec::new(),
                links: Vec::new(),
                archived: false,
                created_by: user.id.clone(),
                created_at: at,
                modified_at: at,
                folder: None,
                part_type: String::new(),
            };
            let out = view(state, &project, &user);
            state.projects.push(project);
            Ok(out)
        })
    }

    /// Change a project: `name`, `description`, `owner` (a user id or
    /// username; the old owner stays on as an editor) and `archived`. Only
    /// its owner or an administrator. An archived project changes only by
    /// being un-archived (alone or with other fields).
    pub fn update_project(&self, user: &User, id: &str, fields: &Value) -> Result<ProjectView, Error> {
        let fields = fields.as_object().cloned().ok_or_else(|| Error::bad_request("send an object of fields"))?;
        for key in fields.keys() {
            if !matches!(key.as_str(), "name" | "description" | "owner" | "archived" | "part_type") {
                return Err(Error::bad_request(format!("'{key}' is not a field of a project that can be changed")));
            }
        }
        let text = |key: &str| -> Result<Option<String>, Error> {
            match fields.get(key) {
                None | Some(Value::Null) => Ok(None),
                Some(Value::String(s)) => Ok(Some(s.clone())),
                Some(_) => Err(Error::bad_request(format!("'{key}' is text"))),
            }
        };
        let name = text("name")?.map(|n| clean_name(&n)).transpose()?;
        let description = text("description")?.map(|d| clean_text(&d, "description")).transpose()?;
        let owner = text("owner")?;
        let part_type = text("part_type")?.map(|t| t.trim().to_string());
        let archived = match fields.get("archived") {
            None | Some(Value::Null) => None,
            Some(Value::Bool(b)) => Some(*b),
            Some(_) => Err(Error::bad_request("'archived' is true or false"))?,
        };
        let (user, id) = (user.clone(), id.to_string());
        self.mutate(move |state| {
            let project = managed(state, &user, &id)?.clone();
            let unarchiving = archived == Some(false);
            if project.archived && !unarchiving && (name.is_some() || description.is_some() || owner.is_some()) {
                not_archived(&project)?;
            }
            if let Some(name) = &name {
                check_unique(state, name, &project.id)?;
            }
            if let Some(kind) = part_type.as_deref().filter(|t| !t.is_empty()) {
                if state.part_type(kind).is_none() {
                    return Err(Error::bad_request(format!("no part type '{kind}'")));
                }
            }
            let new_owner = match &owner {
                Some(key) => {
                    let to = user_by_key(state, key)?;
                    if !to.active {
                        return Err(Error::bad_request(format!("{} is not an active user", to.username)));
                    }
                    Some(to.id.clone())
                }
                None => None,
            };
            let p = find_mut(state, &id)?;
            if let Some(name) = name {
                p.name = name;
            }
            if let Some(description) = description {
                p.description = description;
            }
            if let Some(to) = new_owner.filter(|to| *to != p.owner) {
                let old = std::mem::replace(&mut p.owner, to.clone());
                p.members.retain(|m| m.user != to);
                if !p.members.iter().any(|m| m.user == old) {
                    p.members.push(ProjectMember { user: old, role: ProjectRole::Editor });
                }
            }
            if let Some(archived) = archived {
                p.archived = archived;
            }
            if let Some(kind) = part_type {
                p.part_type = kind;
            }
            p.modified_at = now();
            let p = p.clone();
            Ok(view(state, &p, &user))
        })
    }

    /// Add `who` (a user id or username) as a member with `role`, or change
    /// a member's role. The owner is not a member and cannot be made one.
    pub fn set_project_member(&self, user: &User, id: &str, who: &str, role_name: &str) -> Result<ProjectView, Error> {
        let role = match role_name.trim() {
            "editor" => ProjectRole::Editor,
            "viewer" => ProjectRole::Viewer,
            other => return Err(Error::bad_request(format!("a member is an editor or a viewer, not '{other}'"))),
        };
        let (user, id, who) = (user.clone(), id.to_string(), who.to_string());
        self.mutate(move |state| {
            let project = managed(state, &user, &id)?;
            not_archived(project)?;
            let member = user_by_key(state, &who)?;
            if !member.active {
                return Err(Error::bad_request(format!("{} is not an active user", member.username)));
            }
            if member.id == project.owner {
                return Err(Error::bad_request(format!("{} owns '{}'", member.username, project.name)));
            }
            let member = member.id.clone();
            let p = find_mut(state, &id)?;
            match p.members.iter_mut().find(|m| m.user == member) {
                Some(m) => m.role = role,
                None => p.members.push(ProjectMember { user: member, role }),
            }
            p.modified_at = now();
            let p = p.clone();
            Ok(view(state, &p, &user))
        })
    }

    /// Remove a member: the owner or an administrator, or the member leaving.
    pub fn remove_project_member(&self, user: &User, id: &str, who: &str) -> Result<(), Error> {
        let (user, id, who) = (user.clone(), id.to_string(), who.to_string());
        self.mutate(move |state| {
            let (project, my_role) = readable(state, &user, &id)?;
            let member = user_by_key(state, &who)?.id.clone();
            if member != user.id && my_role != ProjectRole::Owner {
                return Err(Error::forbidden(format!("only the owner of '{}' or an administrator removes another member", project.name)));
            }
            if member != user.id {
                not_archived(project)?;
            }
            let p = find_mut(state, &id)?;
            let before = p.members.len();
            p.members.retain(|m| m.user != member);
            if p.members.len() == before {
                return Err(Error::not_found("member"));
            }
            p.modified_at = now();
            Ok(())
        })
    }

    /// Link a PLM record into a project: its owner, an administrator or an
    /// editor. The same target again answers the link already there.
    pub fn add_project_link(&self, user: &User, id: &str, ask: &NewLink) -> Result<LinkView, Error> {
        let label: String = ask.label.trim().chars().filter(|c| !c.is_control()).collect();
        if label.chars().count() > MAX_NAME {
            return Err(Error::bad_request(format!("a link label is at most {MAX_NAME} characters")));
        }
        let note = clean_text(&ask.note, "link note")?;
        let (user, id, ask) = (user.clone(), id.to_string(), ask.clone());
        self.mutate(move |state| {
            let (project, my_role) = readable(state, &user, &id)?;
            not_archived(project)?;
            if my_role < ProjectRole::Editor {
                return Err(Error::forbidden(format!("a viewer of '{}' cannot add links", project.name)));
            }
            let (part_id, revision_id, entry_id, attachment_id) = target_of(state, &user, &ask)?;
            let same = project.links.iter().find(|l| {
                l.kind == ask.kind && l.part_id == part_id && l.revision_id == revision_id && l.entry_id == entry_id && l.attachment_id == attachment_id
            });
            if let Some(same) = same {
                return Ok(link_view(state, same));
            }
            let link = ProjectLink {
                id: crate::auth::new_id(),
                kind: ask.kind,
                part_id,
                revision_id,
                entry_id,
                attachment_id,
                label,
                note,
                added_by: user.id.clone(),
                added_at: now(),
            };
            let out = link_view(state, &link);
            let p = find_mut(state, &id)?;
            p.links.push(link);
            p.modified_at = now();
            Ok(out)
        })
    }

    /// Remove a link: the owner or an administrator, or the editor who added it.
    pub fn remove_project_link(&self, user: &User, id: &str, link_id: &str) -> Result<(), Error> {
        let (user, id, link_id) = (user.clone(), id.to_string(), link_id.to_string());
        self.mutate(move |state| {
            let (project, my_role) = readable(state, &user, &id)?;
            not_archived(project)?;
            let link = project.links.iter().find(|l| l.id == link_id).ok_or_else(|| Error::not_found("project link"))?;
            let own = my_role == ProjectRole::Editor && link.added_by == user.id;
            if my_role != ProjectRole::Owner && !own {
                return Err(Error::forbidden("only the project's owner, an administrator or the editor who added a link removes it"));
            }
            let p = find_mut(state, &id)?;
            p.links.retain(|l| l.id != link_id);
            p.modified_at = now();
            Ok(())
        })
    }

    /// What the project's workspace folder gets under `PLM/`
    /// ([`crate::project_workspaces::materialise`]).
    pub fn project_plan(&self, id: &str) -> Result<crate::project_workspaces::Plan, Error> {
        self.read(|state| {
            let project = find(state, id)?;
            Ok(plan(state, project))
        })
    }
}

// ===========================================================================
// What the workspace folder is given
// ===========================================================================

/// The read-only copies a project's links put in its workspace folder, and
/// the `PLM/Project links.md` that lists every link.
///
/// * A part link: the document of its newest revision, a revision link the
///   pinned one, as `PLM/<number> rev <label>.nbrep`.
/// * An attachment link: `PLM/Attachments/<number>[ rev <label>] - <name>`.
/// * A workspace file (or a link to one): its current version, as
///   `PLM/Files/<name>`; a link entry to a part, that part's model as above.
///   A folder is listed only.
pub fn plan(state: &State, project: &Project) -> crate::project_workspaces::Plan {
    use crate::project_workspaces::{Plan, Source};
    let mut plan = Plan::default();
    let mut lines = vec![
        format!("# {} — project links", project.name),
        String::new(),
        "Generated by the PLM each time the workspace starts or a link changes. The files under `PLM/` are read-only copies; change the records in the PLM.".to_string(),
        String::new(),
    ];
    if !project.description.is_empty() {
        lines.push(project.description.clone());
        lines.push(String::new());
    }
    lines.push("| Link | Kind | Copy in this folder | Note | Added by |".into());
    lines.push("|---|---|---|---|---|".into());
    let model = |plan: &mut Plan, part_id: &str, revision_id: &str| -> String {
        let Some(part) = state.part(part_id) else { return String::new() };
        let revision = if revision_id.is_empty() { part.latest() } else { part.revision(revision_id) };
        let Some(revision) = revision else { return String::new() };
        if revision.content_hash.is_empty() {
            return "(no document yet)".into();
        }
        plan.add(&format!("{} rev {}.nbrep", part.number, revision.label), Source::Document(revision.document_key(&part.id)))
    };
    for link in &project.links {
        let target = resolve(state, link);
        let copy = if target.missing {
            "(missing)".to_string()
        } else {
            match link.kind {
                ProjectLinkKind::Part => model(&mut plan, &link.part_id, ""),
                ProjectLinkKind::Revision => model(&mut plan, &link.part_id, &link.revision_id),
                ProjectLinkKind::Attachment => match crate::attach::locate_scoped(state, &link.attachment_id, &link.part_id, &link.revision_id) {
                    Some(found) => {
                        let rev = if found.revision_label.is_empty() { String::new() } else { format!(" rev {}", found.revision_label) };
                        plan.add(&format!("Attachments/{}{rev} - {}", found.number, found.attachment.name), Source::Blob(found.attachment.sha256.clone()))
                    }
                    None => String::new(),
                },
                ProjectLinkKind::WorkspaceEntry => match state.workspace.get(&link.entry_id) {
                    Some(e) if e.kind == WorkspaceKind::File => match e.versions.last() {
                        Some(v) => plan.add(&format!("Files/{}", e.name), Source::Blob(v.sha256.clone())),
                        None => String::new(),
                    },
                    Some(e) => match &e.link {
                        Some(l) if !l.file_id.is_empty() => match state.workspace.get(&l.file_id).and_then(|f| f.versions.last().map(|v| (f, v))) {
                            Some((f, v)) => plan.add(&format!("Files/{}", f.name), Source::Blob(v.sha256.clone())),
                            None => String::new(),
                        },
                        Some(l) if !l.part_id.is_empty() && l.attachment_id.is_empty() => model(&mut plan, &l.part_id, &l.revision_id),
                        Some(l) if !l.attachment_id.is_empty() => match crate::attach::locate_scoped(state, &l.attachment_id, &l.part_id, &l.revision_id) {
                            Some(found) => plan.add(&format!("Attachments/{} - {}", found.number, found.attachment.name), Source::Blob(found.attachment.sha256.clone())),
                            None => String::new(),
                        },
                        _ => "(folder: open it in the PLM)".into(),
                    },
                    None => String::new(),
                },
            }
        };
        let cell = |s: &str| s.replace('|', "\\|").replace('\n', " ");
        let added_by = state.user(&link.added_by).map(|u| u.username.clone()).unwrap_or_default();
        let copy = if copy.starts_with('(') || copy.is_empty() { copy } else { format!("`PLM/{copy}`") };
        lines.push(format!(
            "| {} | {} | {} | {} | {} |",
            cell(&target.title),
            link.kind.as_str().replace('_', " "),
            cell(&copy),
            cell(&link.note),
            cell(&added_by)
        ));
    }
    if project.links.is_empty() {
        lines.push("| (no links yet) | | | | |".into());
    }
    lines.push(String::new());
    plan.index = lines.join("\n");
    plan
}
