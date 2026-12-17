use super::*;

/// An AUX edge's width at rest, in CSS px ([`GlobalStyles::edge_aux`]).
const AUX_EDGE_WIDTH_PX: f32 = 1.0;

impl RenderCore {
    /// The base face color of one solid under the active settings, in LINEAR
    /// space (converted with f64 precision so artifact bytes stay stable); a
    /// display with an `opacity` carries it as the alpha (the blended pass
    /// reads it, the opaque pass skips such a solid).
    fn face_base_color(solid: &SolidDisplay, settings: &RenderSettings) -> Rgba {
        let mut color = Self::face_base_color_opaque(solid, settings);
        if solid.opacity.is_some() || solid.model_opacity.is_some() {
            color[3] = solid.base_opacity();
        }
        color
    }

    fn face_base_color_opaque(solid: &SolidDisplay, settings: &RenderSettings) -> Rgba {
        if let Some(rgb) = solid.color_override {
            return Self::opaque_linear(rgb);
        }
        match settings.face_color_mode {
            FaceColorMode::HashedBySolid => {
                let srgb = solid_color_srgb(&solid.name);
                [
                    srgb_to_linear(srgb[0]) as f32,
                    srgb_to_linear(srgb[1]) as f32,
                    srgb_to_linear(srgb[2]) as f32,
                    1.0,
                ]
            }
            FaceColorMode::Uniform => {
                let c = settings.face_color;
                [
                    srgb_to_linear(c[0] as f64) as f32,
                    srgb_to_linear(c[1] as f64) as f32,
                    srgb_to_linear(c[2] as f64) as f32,
                    c[3],
                ]
            }
        }
    }

    /// One sRGB model colour as an opaque LINEAR `Rgba` — the conversion the
    /// solid's base style and the per-face palette must share.
    fn opaque_linear(rgb: [f32; 3]) -> Rgba {
        [
            srgb_to_linear(rgb[0] as f64) as f32,
            srgb_to_linear(rgb[1] as f64) as f32,
            srgb_to_linear(rgb[2] as f64) as f32,
            1.0,
        ]
    }

    /// The shading params every face style carries (flat-vs-smooth in `.x`).
    fn style_params(settings: &RenderSettings) -> [f32; 4] {
        [if settings.flat_shading { 1.0 } else { 0.0 }, 0.0, 0.0, 0.0]
    }

    /// The distinct PER-FACE styles of a solid, as `(colour, opacity)` keys in
    /// first-use order, and each face's index into them.
    ///
    /// A face needs a style of its own when it carries its own colour, or
    /// draws at an opacity other than its solid's (a `transparency` attribute
    /// on the face). `None` for the colour means the solid's base colour.
    /// The palette upload and [`Self::restyle`] both read this, so the two
    /// cannot disagree about which slot is which.
    fn face_style_keys(solid: &SolidDisplay) -> (Vec<(Option<[f32; 3]>, f32)>, Vec<Option<u32>>) {
        let base = solid.base_opacity();
        let mut keys: Vec<(Option<[f32; 3]>, f32)> = Vec::new();
        let mut per_face: Vec<Option<u32>> = Vec::with_capacity(solid.faces.len());
        for face in &solid.faces {
            let opacity = solid.face_opacity(face);
            let color = face.analysis_color.or(face.color_override);
            if color.is_none() && opacity == base {
                per_face.push(None);
                continue;
            }
            let key = (color, opacity);
            let slot = match keys.iter().position(|k| *k == key) {
                Some(slot) => slot,
                None => {
                    keys.push(key);
                    keys.len() - 1
                }
            };
            per_face.push(Some(slot as u32));
        }
        (keys, per_face)
    }

    /// The LINEAR colour one [`Self::face_style_keys`] entry draws in; its
    /// alpha is the face's opacity (read by the blended pass only).
    fn face_style_color(solid: &SolidDisplay, settings: &RenderSettings, key: (Option<[f32; 3]>, f32)) -> Rgba {
        let mut color = match key.0 {
            Some(rgb) => Self::opaque_linear(rgb),
            None => Self::face_base_color_opaque(solid, settings),
        };
        color[3] = key.1;
        color
    }

    /// Build this solid's PER-FACE style palette, de-duplicated by colour and
    /// opacity, and the per-face index into it.
    ///
    /// Faces sharing a style share one uniform buffer, so an imported body
    /// painted in three colours costs three buffers however many faces it has —
    /// and the draw loop can still coalesce a contiguous run of same-styled
    /// faces into one call. A solid with no per-face styles returns an EMPTY
    /// palette, which is what re-arms the whole-mesh fast path.
    fn face_style_palette(
        &self,
        solid: &SolidDisplay,
        settings: &RenderSettings,
    ) -> (Vec<StyleBuf>, Vec<Option<u32>>) {
        let (keys, per_face) = Self::face_style_keys(solid);
        let params = Self::style_params(settings);
        let styles = keys
            .into_iter()
            .map(|key| {
                let style = StyleBuf::new(&self.device, &self.style_layout, solid.name.as_str());
                style.write(&self.queue, Self::face_style_color(solid, settings, key), params);
                style
            })
            .collect();
        (styles, per_face)
    }

    /// The vertex buffer's contents: positions and normals.
    fn mesh_vertices(mesh: &crate::scene::DisplayMesh) -> Vec<MeshVertex> {
        mesh
            .positions
            .iter()
            .zip(&mesh.normals)
            .map(|(&position, &normal)| MeshVertex { position, normal })
            .collect()
    }

    /// The edge buffer's contents (one instance per polyline segment) and each
    /// edge's instance range.
    fn edge_segments(solid: &SolidDisplay, viewport: bool) -> (Vec<EdgeInstance>, Vec<EdgeRange>) {
        let mut segments: Vec<EdgeInstance> = Vec::new();
        let mut edges = Vec::with_capacity(solid.edges.len());
        for edge in &solid.edges {
            let first_instance = segments.len() as u32;
            let points = solid.viewport.as_ref().filter(|_| viewport && !edge.aux)
                .and_then(|view| view.edges.get(&edge.topo_id)).unwrap_or(&edge.polyline);
            for pair in points.windows(2) {
                segments.push(EdgeInstance {
                    p0: pair[0],
                    p1: pair[1],
                });
            }
            edges.push(EdgeRange {
                first_instance,
                instance_count: segments.len() as u32 - first_instance,
                style: None,
            });
        }
        (segments, edges)
    }

    /// The distinct (colour, opacity) looks among a solid's edges, and each
    /// edge's index into them (`None`: the theme's edge style).
    fn edge_style_keys(solid: &SolidDisplay) -> (Vec<(Option<[f32; 3]>, f32)>, Vec<Option<u32>>) {
        let mut keys: Vec<(Option<[f32; 3]>, f32)> = Vec::new();
        let mut per_edge: Vec<Option<u32>> = Vec::with_capacity(solid.edges.len());
        for edge in &solid.edges {
            if !edge.is_styled() {
                per_edge.push(None);
                continue;
            }
            let key = (edge.color_override, edge.opacity.unwrap_or(1.0).clamp(0.0, 1.0));
            let slot = match keys.iter().position(|k| *k == key) {
                Some(slot) => slot,
                None => {
                    keys.push(key);
                    keys.len() - 1
                }
            };
            per_edge.push(Some(slot as u32));
        }
        (keys, per_edge)
    }

    /// Write one per-edge look's four state buffers for these settings.
    fn write_edge_style(&self, style: &EdgeStyle, settings: &RenderSettings, key: (Option<[f32; 3]>, f32)) {
        let q = &self.queue;
        let params = [settings.edge_width_px, EDGE_NUDGE, 0.0, 0.0];
        let (color, opacity) = key;
        // Edge colours are written out as they are (`fs_edge`), so the
        // metadata's sRGB value is used directly, like the theme's.
        let mut base = match color {
            Some([r, g, b]) => [r, g, b, 1.0],
            None => settings.edge_color,
        };
        let mut hidden = base;
        base[3] *= opacity;
        hidden[3] = settings.hidden_edge_alpha * opacity;
        style.base.write(q, base, params);
        style.hidden.write(q, hidden, params);
        // Picked or hovered: the emphasis colour, at the edge's own opacity so
        // a transparency drag shows while the edge is selected, but never so
        // clear that the pick cannot be seen.
        let emphasis = |mut rgba: Rgba| {
            rgba[3] *= opacity.max(EMPHASIS_EDGE_MIN_OPACITY);
            rgba
        };
        // Wider than at rest, as the theme's own selected edge (`edge_selected`).
        let emphasised = [settings.edge_width_px + SELECTED_EDGE_EXTRA_PX, EDGE_NUDGE * 1.5, 0.0, 0.0];
        style.selected.write(q, emphasis(settings.edge_selected_color), emphasised);
        style.hovered.write(q, emphasis(settings.hover_color), emphasised);
    }

    /// Build this solid's per-edge style palette and the per-edge index into it.
    fn edge_style_palette(&self, solid: &SolidDisplay, settings: &RenderSettings) -> (Vec<EdgeStyle>, Vec<Option<u32>>) {
        let (keys, per_edge) = Self::edge_style_keys(solid);
        let styles = keys
            .into_iter()
            .map(|key| {
                let buf = || StyleBuf::new(&self.device, &self.style_layout, solid.name.as_str());
                let style = EdgeStyle { base: buf(), selected: buf(), hovered: buf(), hidden: buf() };
                self.write_edge_style(&style, settings, key);
                style
            })
            .collect();
        (styles, per_edge)
    }

    /// The point buffer's contents: one instance per vertex.
    fn point_instances(solid: &SolidDisplay) -> Vec<PointInstance> {
        solid
            .vertices
            .iter()
            .map(|v| PointInstance {
                center: [
                    v.position[0] as f32,
                    v.position[1] as f32,
                    v.position[2] as f32,
                ],
            })
            .collect()
    }

    /// Re-pose a solid whose buffers hold the same SHAPE (a rigid move): rewrite
    /// its vertex, edge and point buffers in place. `false` (nothing written)
    /// when any count differs, so the caller rebuilds instead.
    fn repose_solid(&self, existing: &GpuSolid, solid: &SolidDisplay) -> bool {
        let mesh = solid.viewport.as_ref().filter(|_| existing.viewport).map_or(&solid.mesh, |view| &view.mesh);
        let vertices = Self::mesh_vertices(mesh);
        let (segments, edges) = Self::edge_segments(solid, existing.viewport);
        let points = Self::point_instances(solid);
        let same = vertices.len() as u32 == existing.vertex_count
            && segments.len() as u32 == existing.edge_instances
            && edges.len() == existing.edges.len()
            && points.len() as u32 == existing.point_count
            && solid.faces.len() == existing.faces.len()
            && existing.edge_buf.is_some() == !segments.is_empty()
            && existing.point_buf.is_some() == !points.is_empty();
        if !same {
            return false;
        }
        self.queue.write_buffer(&existing.vertex_buf, 0, bytemuck::cast_slice(&vertices));
        if let Some(buf) = &existing.edge_buf {
            self.queue.write_buffer(buf, 0, bytemuck::cast_slice(&segments));
        }
        if let Some(buf) = &existing.point_buf {
            self.queue.write_buffer(buf, 0, bytemuck::cast_slice(&points));
        }
        true
    }

    fn upload_solid(&self, solid: &SolidDisplay, settings: &RenderSettings, viewport: bool) -> GpuSolid {
        let view = solid.viewport.as_ref().filter(|_| viewport);
        let mesh = view.map_or(&solid.mesh, |view| &view.mesh);
        let face_range = |index: usize, face: &crate::scene::FaceDisplay| {
            view.map_or([face.tri_start, face.tri_count], |view| view.face_ranges[index])
        };
        let vertices = Self::mesh_vertices(mesh);
        let vertex_buf = self
            .device
            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(solid.name.as_str()),
                contents: bytemuck::cast_slice(&vertices),
                // COPY_DST: a rigid re-pose rewrites it in place.
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            });
        let index_buf = self
            .device
            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(solid.name.as_str()),
                contents: bytemuck::cast_slice(&mesh.indices),
                usage: wgpu::BufferUsages::INDEX,
            });
        // Wireframe line-list, built PER FACE and de-duplicated inside each face.
        //
        // The obvious expansion — every triangle (a,b,c) → (a,b),(b,c),(c,a) —
        // emits each of a face's INTERIOR edges twice, once from each of the two
        // triangles that share it. That is two-thirds of the segments on a typical
        // tessellation: twice the index data to upload and hold, and twice the
        // vertex work per frame to draw two collinear lines on top of each other.
        // The wire pipeline does not blend (`color_target(None)` in `pipelines.rs`),
        // so the second draw of a segment lands on the same pixels in the same
        // colour at the same depth — it was never visible.
        //
        // De-duplicating WITHIN a face, rather than across the whole mesh, is what
        // keeps each face's segments CONTIGUOUS, which is what lets the hidden-face
        // path below address them by range the way the shaded path addresses
        // triangle ranges. The seam between two faces stays doubled (once per
        // owning face) — a small fraction, and the price of a face still being able
        // to hide its own wireframe.
        let tri_total = mesh.indices.len() / 3;
        let mut wire_indices: Vec<u32> = Vec::with_capacity(mesh.indices.len());
        let mut wire_ranges: Vec<(u32, u32)> = Vec::with_capacity(solid.faces.len());
        let mut covered = vec![false; tri_total];
        let mut seen: HashSet<(u32, u32), BuildEdgeHasher> = HashSet::default();
        let emit_triangle = |wire: &mut Vec<u32>,
                                 seen: &mut HashSet<(u32, u32), BuildEdgeHasher>,
                                 tri: usize| {
            let idx = [
                mesh.indices[tri * 3],
                mesh.indices[tri * 3 + 1],
                mesh.indices[tri * 3 + 2],
            ];
            for k in 0..3 {
                let (a, b) = (idx[k], idx[(k + 1) % 3]);
                let key = if a < b { (a, b) } else { (b, a) };
                if seen.insert(key) {
                    wire.push(a);
                    wire.push(b);
                }
            }
        };
        for (index, face) in solid.faces.iter().enumerate() {
            let first = wire_indices.len() as u32;
            seen.clear();
            let [start, count] = face_range(index, face);
            let start = (start as usize).min(tri_total);
            let end = (start + count as usize).min(tri_total);
            for tri in start..end {
                covered[tri] = true;
                emit_triangle(&mut wire_indices, &mut seen, tri);
            }
            wire_ranges.push((first, wire_indices.len() as u32 - first));
        }
        // Any triangle no face claims still belongs in the whole-mesh draw — the
        // fast path draws the buffer end to end. It is addressed by no face range,
        // exactly as before: the per-face path could never reach it either.
        seen.clear();
        for tri in 0..tri_total {
            if !covered[tri] {
                emit_triangle(&mut wire_indices, &mut seen, tri);
            }
        }
        let wire_index_count = wire_indices.len() as u32;
        let wire_index_buf = self
            .device
            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(solid.name.as_str()),
                contents: bytemuck::cast_slice(&wire_indices),
                usage: wgpu::BufferUsages::INDEX,
            });
        let (face_styles, face_style_index) = self.face_style_palette(solid, settings);
        let faces: Vec<FaceRange> = solid
            .faces
            .iter()
            .zip(&face_style_index)
            .zip(&wire_ranges)
            .enumerate()
            .map(|(index, ((face, style), &(wire_first, wire_count)))| {
                let [start, count] = face_range(index, face);
                FaceRange {
                    first_index: start * 3,
                    index_count: count * 3,
                    wire_first,
                    wire_count,
                    style: *style,
                    translucent: solid.face_opacity(face) < 1.0,
                }
            })
            .collect();
        let base_translucent = solid.base_opacity() < 1.0;
        let mixed_translucency = faces.iter().any(|face| face.translucent != base_translucent);

        let (segments, mut edges) = Self::edge_segments(solid, viewport);
        let (edge_styles, edge_style_index) = self.edge_style_palette(solid, settings);
        for (range, style) in edges.iter_mut().zip(edge_style_index) {
            range.style = style;
        }
        let occludable_edge_instances = solid
            .edges
            .iter()
            .zip(&edges)
            .find(|(edge, _)| edge.aux)
            .map_or(segments.len() as u32, |(_, range): (_, &EdgeRange)| range.first_instance);
        let edge_buf = (!segments.is_empty()).then(|| {
            self.device
                .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some(solid.name.as_str()),
                    contents: bytemuck::cast_slice(&segments),
                    usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                })
        });

        let points = Self::point_instances(solid);
        let point_buf = (!points.is_empty()).then(|| {
            self.device
                .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some(solid.name.as_str()),
                    contents: bytemuck::cast_slice(&points),
                    usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                })
        });

        let base_style = StyleBuf::new(&self.device, &self.style_layout, solid.name.as_str());
        base_style.write(
            &self.queue,
            Self::face_base_color(solid, settings),
            Self::style_params(settings),
        );

        GpuSolid {
            revision: solid.revision,
            viewport,
            index_count: mesh.indices.len() as u32,
            shape: Self::shape_of(solid),
            vertex_count: vertices.len() as u32,
            face_styles,
            base_translucent,
            mixed_translucency,
            vertex_buf,
            index_buf,
            wire_index_buf,
            wire_index_count,
            faces,
            edge_buf,
            edges,
            edge_styles,
            edge_instances: segments.len() as u32,
            occludable_edge_instances,
            point_buf,
            point_count: points.len() as u32,
            base_style,
            boundary: None,
            // Its pose slot is given by the sync. Uploaded as it is shown,
            // so drawn through no pose; its buffers hold its shape's own
            // geometry only when it is not a pose itself.
            model_slot: 0,
            holds_shape: solid.shape_revision == 0,
        }
    }

    /// Bring the GPU scene in line with the display scene: new/changed solids
    /// upload, unchanged solids keep their buffers (R10), removed solids drop
    /// theirs. `settings_generation` invalidates per-solid style buffers only.
    pub fn sync_scene(
        &self,
        gpu: &mut GpuScene,
        scene: &RenderScene,
        settings: &RenderSettings,
        settings_generation: u64,
    ) {
        self.sync_scene_geometry(gpu, scene, settings, settings_generation, false);
    }

    pub fn sync_viewport_scene(
        &self,
        gpu: &mut GpuScene,
        scene: &RenderScene,
        settings: &RenderSettings,
        settings_generation: u64,
    ) {
        self.sync_scene_geometry(gpu, scene, settings, settings_generation, scene.line_art.is_none());
    }

    fn sync_scene_geometry(
        &self,
        gpu: &mut GpuScene,
        scene: &RenderScene,
        settings: &RenderSettings,
        settings_generation: u64,
        viewport: bool,
    ) {
        gpu.order.clear();
        let models = gpu.models.get_or_insert_with(|| ModelArena::new(&self.device, &self.model_layout, scene.solids().len() as u32));
        let mut seen: Vec<&str> = Vec::with_capacity(scene.solids().len());
        for solid in scene.solids() {
            let viewport = viewport && solid.viewport.is_some();
            gpu.order.push(solid.name.clone());
            seen.push(solid.name.as_str());
            let refresh_style = gpu.settings_generation != settings_generation;
            match gpu.solids.get_mut(&solid.name) {
                Some(existing) if existing.revision == solid.revision && existing.viewport == viewport => {
                    if refresh_style {
                        self.restyle(existing, solid, settings);
                    }
                }
                // The shape whose geometry the buffers hold, shown through a
                // pose (an exploded view's step) or as it is: one matrix
                // write, nothing of the mesh rewritten.
                Some(existing)
                    if existing.holds_shape
                        && existing.viewport == viewport
                        && existing.shape == Self::shape_of(solid)
                        && (solid.pose.is_some() || solid.shape_revision == 0) =>
                {
                    models.set(existing.model_slot, solid.pose.as_ref());
                    existing.revision = solid.revision;
                    gpu.pose_writes += 1;
                    if refresh_style {
                        self.restyle(existing, solid, settings);
                    }
                }
                // The same shape moved rigidly (a live drag frame, its
                // restore): rewrite positions in place, rebuild nothing.
                Some(existing) if existing.viewport == viewport && existing.shape == Self::shape_of(solid) && self.repose_solid(existing, solid) => {
                    // The buffers now hold this pose itself, drawn as it is.
                    models.set(existing.model_slot, None);
                    existing.holds_shape = false;
                    existing.revision = solid.revision;
                    gpu.reposes += 1;
                    if refresh_style {
                        self.restyle(existing, solid, settings);
                    }
                }
                _ => {
                    let mut uploaded = self.upload_solid(solid, settings, viewport);
                    match gpu.solids.get(&solid.name) {
                        Some(replaced) => uploaded.model_slot = replaced.model_slot,
                        None => uploaded.model_slot = models.alloc(),
                    }
                    models.set(uploaded.model_slot, None);
                    gpu.solids.insert(solid.name.clone(), uploaded);
                    gpu.uploads += 1;
                }
            }
        }
        let seen: std::collections::HashSet<&str> = seen.into_iter().collect();
        gpu.solids.retain(|name, solid| {
            let keep = seen.contains(name.as_str());
            if !keep {
                models.release(solid.model_slot);
            }
            keep
        });
        models.flush(&self.device, &self.queue, &self.model_layout);
        gpu.settings_generation = settings_generation;
    }

    /// The shape a display's buffers would hold: its `shape_revision` when it
    /// is a rigid move of another revision, else its own revision.
    fn shape_of(solid: &SolidDisplay) -> u64 {
        if solid.shape_revision != 0 {
            solid.shape_revision
        } else {
            solid.revision
        }
    }

    /// Rewrite a held solid's base and per-face styles for new settings.
    fn restyle(&self, existing: &GpuSolid, solid: &SolidDisplay, settings: &RenderSettings) {
        let params = Self::style_params(settings);
        existing.base_style.write(&self.queue, Self::face_base_color(solid, settings), params);
        // The per-face palette carries the same shading params, so it restyles
        // with the base or flat shading would stop applying to individually
        // coloured faces.
        let (keys, _) = Self::face_style_keys(solid);
        for (style, key) in existing.face_styles.iter().zip(keys) {
            style.write(&self.queue, Self::face_style_color(solid, settings, key), params);
        }
        // The per-edge palette carries the edge width and the theme's edge
        // and emphasis colours.
        let (keys, _) = Self::edge_style_keys(solid);
        for (style, key) in existing.edge_styles.iter().zip(keys) {
            self.write_edge_style(style, settings, key);
        }
    }

    /// Upload a scene from scratch (artifact/one-shot path).
    pub fn upload_scene(&self, scene: &RenderScene) -> GpuScene {
        self.upload_scene_with(scene, &RenderSettings::artifact())
    }

    pub fn upload_scene_with(&self, scene: &RenderScene, settings: &RenderSettings) -> GpuScene {
        let mut gpu = GpuScene::default();
        self.sync_scene(&mut gpu, scene, settings, 0);
        gpu
    }

    pub(super) fn ensure_targets(&mut self, width: u32, height: u32) {
        if let Some(targets) = &self.targets {
            if targets.width == width && targets.height == height {
                return;
            }
        }
        let size = wgpu::Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        };
        let msaa = self.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("msaa color"),
            size,
            mip_level_count: 1,
            sample_count: SAMPLES,
            dimension: wgpu::TextureDimension::D2,
            format: self.format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        });
        let depth = self.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("depth"),
            size,
            mip_level_count: 1,
            sample_count: SAMPLES,
            dimension: wgpu::TextureDimension::D2,
            format: DEPTH_FORMAT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        });
        self.targets = Some(CachedTargets {
            width,
            height,
            msaa_view: msaa.create_view(&Default::default()),
            depth_view: depth.create_view(&Default::default()),
        });
    }

    pub(super) fn write_global_styles(&self, settings: &RenderSettings) {
        let flat = if settings.flat_shading { 1.0 } else { 0.0 };
        let face = |c: Rgba| -> Rgba {
            [
                srgb_to_linear(c[0] as f64) as f32,
                srgb_to_linear(c[1] as f64) as f32,
                srgb_to_linear(c[2] as f64) as f32,
                c[3],
            ]
        };
        let s = &self.styles;
        let q = &self.queue;
        s.face_selected
            .write(q, face(settings.face_selected_color), [flat, 0.0, 0.0, 0.0]);
        s.face_hovered
            .write(q, face(settings.hover_color), [flat, 0.0, 0.0, 0.0]);
        // A context face picked or hovered: its selection colour, kept see-through.
        let translucent = |rgba: [f32; 4], alpha: f32| [rgba[0], rgba[1], rgba[2], alpha];
        self.context_selected.write(q, translucent(settings.face_selected_color, 0.6), [0.0; 4]);
        self.context_hovered.write(q, translucent(settings.hover_color, 0.45), [0.0; 4]);
        let edge_params = [settings.edge_width_px, EDGE_NUDGE, 0.0, 0.0];
        s.edge_base.write(q, settings.edge_color, edge_params);
        // A selected or hovered edge is drawn WIDER than an edge at rest, with
        // the selected-face outline's extra nudge, so it reads at a glance:
        // at the shipped 1 px edge width it was a 1 px line that only its
        // colour told apart (owner 2026-12-06: "you can no longer see what
        // you have clicked on and selected", an edge or a corner).
        let emphasised_edge = [settings.edge_width_px + SELECTED_EDGE_EXTRA_PX, EDGE_NUDGE * 1.5, 0.0, 0.0];
        s.edge_selected.write(q, settings.edge_selected_color, emphasised_edge);
        s.edge_hovered.write(q, settings.hover_color, emphasised_edge);
        let mut hidden = settings.edge_color;
        hidden[3] = settings.hidden_edge_alpha;
        s.edge_hidden.write(q, hidden, edge_params);
        // An AUX edge at rest is the theme's edge at hairline WIDTH: a board's
        // copper outline is thousands of edges a fraction of a millimetre
        // apart, and at the full width the outlines of a track field crowd
        // the gaps between its tracks. (Too coarse a view does not draw them
        // at all — `frame::AUX_EDGE_MAX_WORLD_PER_PIXEL`.)
        s.edge_aux.write(q, settings.edge_color, [AUX_EDGE_WIDTH_PX, EDGE_NUDGE, 0.0, 0.0]);
        // Selected-face boundary: selected-edge color, slightly wider, extra
        // nudge so it reads as an outline on top of the fill.
        s.boundary.write(
            q,
            settings.edge_selected_color,
            [settings.edge_width_px + 1.0, EDGE_NUDGE * 1.5, 0.0, 0.0],
        );
        let point_params = [settings.vertex_size_px, 0.0, 0.0, 0.0];
        s.point_base.write(q, settings.vertex_color, point_params);
        // A selected or hovered vertex: a dot clearly bigger than the dots at
        // rest (it was one pixel bigger, the same size to the eye).
        let emphasised_point = [settings.vertex_size_px + SELECTED_VERTEX_EXTRA_PX, 0.0, 0.0, 0.0];
        s.point_selected.write(q, settings.vertex_selected_color, emphasised_point);
        s.point_hovered.write(q, settings.hover_color, emphasised_point);
        let axis_params = [2.0, EDGE_NUDGE, 0.0, 0.0];
        s.axis_x.write(q, [0.91, 0.30, 0.32, 1.0], axis_params);
        s.axis_y.write(q, [0.27, 0.80, 0.42, 1.0], axis_params);
        s.axis_z.write(q, [0.23, 0.51, 0.96, 1.0], axis_params);
        // Overlay-widget line width (color is per-instance from the gizmo).
        s.overlay_line.write(q, [1.0, 1.0, 1.0, 1.0], [2.5, 0.0, 0.0, 0.0]);
        // Line art: the step pictures' colours (thumbnail::line_art), faces
        // unlit (params.y), edges and outlines in sRGB.
        use crate::thumbnail::line_art as la;
        let srgb = |c: [f32; 3]| [c[0], c[1], c[2], 1.0];
        s.line_art_placed_face.write(q, face(srgb(la::PLACED_FILL)), [0.0, 1.0, 0.0, 0.0]);
        s.line_art_adding_face.write(q, face(srgb(la::ADDING_FILL)), [0.0, 1.0, 0.0, 0.0]);
        s.line_art_placed_edge.write(q, srgb(la::PLACED_EDGE), [1.0, EDGE_NUDGE, 0.0, 0.0]);
        s.line_art_adding_edge.write(q, srgb(la::INK), [1.2, EDGE_NUDGE, 0.0, 0.0]);
        s.line_art_placed_outline.write(q, srgb(la::PLACED_OUTLINE), [LINE_ART_PLACED_OUTLINE_PX, LINE_ART_OUTLINE_DEPTH, 0.0, 0.0]);
        s.line_art_adding_outline.write(q, srgb(la::INK), [LINE_ART_ADDING_OUTLINE_PX, LINE_ART_OUTLINE_DEPTH, 0.0, 0.0]);
    }

    /// Rebuild the selected/hovered-face boundary outline buffer for one solid
    /// when the emphasis or the solid changed. The boundary of a face's
    /// triangle range = mesh edges used an odd number of times inside it.
    pub(super) fn sync_boundary(&self, gpu_solid: &mut GpuSolid, solid: &SolidDisplay, emphasis: &Emphasis) {
        if let Some(boundary) = &gpu_solid.boundary {
            if boundary.emphasis_generation == emphasis.generation
                && boundary.revision == solid.revision
            {
                return;
            }
        }
        let mut segments: Vec<EdgeInstance> = Vec::new();
        let mesh = solid.viewport.as_ref().filter(|_| gpu_solid.viewport).map_or(&solid.mesh, |view| &view.mesh);
        for (face, range) in solid.faces.iter().zip(&gpu_solid.faces) {
            if range.index_count == 0 {
                continue;
            }
            let state = emphasis.face_state(&solid.name, &face.name);
            if state == EmphasisState::Base {
                continue;
            }
            let mut edge_use: HashMap<(u32, u32), u32> = HashMap::new();
            let start = range.first_index as usize / 3;
            let end = (start + range.index_count as usize / 3).min(mesh.indices.len() / 3);
            for tri in start..end {
                let idx = [
                    mesh.indices[tri * 3],
                    mesh.indices[tri * 3 + 1],
                    mesh.indices[tri * 3 + 2],
                ];
                for k in 0..3 {
                    let a = idx[k];
                    let b = idx[(k + 1) % 3];
                    let key = if a < b { (a, b) } else { (b, a) };
                    *edge_use.entry(key).or_insert(0) += 1;
                }
            }
            let mut boundary: Vec<(u32, u32)> = edge_use
                .into_iter()
                .filter_map(|(key, count)| (count == 1).then_some(key))
                .collect();
            boundary.sort_unstable();
            for (a, b) in boundary {
                segments.push(EdgeInstance {
                    p0: mesh.positions[a as usize],
                    p1: mesh.positions[b as usize],
                });
            }
        }
        let buf = (!segments.is_empty()).then(|| {
            self.device
                .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some("emphasis boundary"),
                    contents: bytemuck::cast_slice(&segments),
                    usage: wgpu::BufferUsages::VERTEX,
                })
        });
        gpu_solid.boundary = Some(BoundaryBuf {
            emphasis_generation: emphasis.generation,
            revision: solid.revision,
            buf,
            count: segments.len() as u32,
        });
    }
}
