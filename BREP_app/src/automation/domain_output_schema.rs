//! Remaining domain receipts, matched to the command producers and harness DTOs.
use serde_json::{json, Value};
use super::schema_dsl::{closed_object_optional, array, nullable};

pub(super) fn ecad_action() -> Value {
    closed_object_optional(json!({"id":{"type":"string"},"workbench":{"enum":["diagram","schematic","pcb","symbol","pads"]}}), &[])
}
#[cfg(not(target_arch = "wasm32"))]
pub(super) fn plm_follow_now() -> Value {
    closed_object_optional(json!({"requests":{"type":"integer","minimum":0},"moves":{"type":"integer","minimum":0}}), &[])
}
#[cfg(not(target_arch = "wasm32"))]
pub(super) fn plm_bake_pass() -> Value {
    let text=json!({"type":"string"});
    let mut variants=Vec::new();
    for (status, extra) in [("done",None),("failed",Some("error")),("dropped",Some("why"))] {
        let mut fields=json!({"id":text,"number":text,"revision":text,"source":text,"status":{"const":status}});
        if let Some(key)=extra { fields[key]=text.clone(); }
        variants.push(closed_object_optional(fields,&[]));
    }
    closed_object_optional(json!({"jobs":array(json!({"oneOf":variants})),"ms":{"type":"integer","minimum":0}}), &[])
}
#[cfg(not(target_arch = "wasm32"))]
pub(super) fn kicad_part_add() -> Value {
    let text=json!({"type":"string"});let maybe=nullable(text.clone());
    closed_object_optional(json!({"id":text,"document":text,"summary":text,"symbol":maybe,"footprint":maybe,
        "pads":{"type":"integer","minimum":0},"model":maybe,"notes":array(text)}), &[])
}
#[cfg(not(target_arch = "wasm32"))]
pub(super) fn kicad_project_check() -> Value {
    let text=json!({"type":"string"});
    let refusal=closed_object_optional(json!({"file":text,"item":text,"reason":text}), &[]);
    let int=json!({"type":"integer"});let flag=json!({"type":"boolean"});
    let point=json!({"type":"array","items":int,"minItems":2,"maxItems":2});
    let kind=|k: &str| json!({"const":k});
    let note=json!({"oneOf":[
        closed_object_optional(json!({"page":text,"kind":kind("text"),"text":text,"at":point,"angle":int,
            "horizontal":text,"vertical":text,"height":int,"width":int,"bold":flag,"italic":flag}), &[]),
        closed_object_optional(json!({"page":text,"kind":kind("line"),"points":array(point.clone()),"width":int,"style":text}), &[]),
        closed_object_optional(json!({"page":text,"kind":kind("image"),"at":point,"scale":text}), &[]),
    ]});
    closed_object_optional(json!({"refusals":array(refusal),"warnings":array(text),"notes":array(note)}), &["notes"])
}
#[cfg(not(target_arch = "wasm32"))]
pub(super) fn kicad_library_search() -> Value {
    let text=json!({"type":"string"});let count=json!({"type":"integer","minimum":0});
    let folder=closed_object_optional(json!({"path":text,"from":text,"exists":{"type":"boolean"}}), &[]);
    let folders=closed_object_optional(json!({"symbols":folder,"footprints":folder,"models":folder}), &[]);
    let row=json!({"id":text,"library":text,"name":text});
    let mut detailed=row.clone();
    detailed.as_object_mut().unwrap().extend(json!({"description":text,"reference":text,"pins":count,
        "footprint":nullable(text.clone()),"footprintFilters":array(text)}).as_object().unwrap().clone());
    let symbols=array(json!({"oneOf":[closed_object_optional(row.clone(),&[]),closed_object_optional(detailed,&[])]}));
    let footprints=array(closed_object_optional(row,&[]));
    let mut variants=Vec::new();
    for (s,f) in [(true,false),(false,true),(true,true)] {
        let mut fields=json!({"folders":folders});
        if s { fields["symbols"]=symbols.clone();fields["symbolMatches"]=count.clone();fields["symbolLibraries"]=count.clone(); }
        if f { fields["footprints"]=footprints.clone();fields["footprintMatches"]=count.clone();fields["footprintLibraries"]=count.clone(); }
        variants.push(closed_object_optional(fields,&[]));
    }
    json!({"type":"object","oneOf":variants})
}
/// The online part library's settings, as cmd_kicad::part_library_settings_json writes them.
fn part_library_settings_object() -> Value {
    let text=json!({"type":"string"});
    closed_object_optional(json!({"tag":text,"server":text,"cache":nullable(text.clone()),"license":text}), &[])
}
pub(super) fn part_library_settings() -> Value {
    closed_object_optional(json!({"settings":part_library_settings_object(),"cleared":{"type":"string"}}), &["cleared"])
}
/// part_library_state: the settings, and the picker (panels::part_library_picker::state_json) or null.
pub(super) fn part_library_state() -> Value {
    let text=json!({"type":"string"});let count=json!({"type":"integer","minimum":0});let maybe=nullable(text.clone());
    let review=closed_object_optional(json!({"symbol":maybe,"footprint":maybe,"pads":count,"model":maybe,"notes":array(text.clone()),
        "fromInstall":array(text.clone()),"downloaded":array(text.clone())}), &[]);
    let picker=closed_object_optional(json!({"source":{"enum":["kicad-online","kicad-installed"]},"tag":text,
        "stage":{"enum":["browse","footprint","parsing","review"]},"busy":{"type":"boolean"},"progress":text,
        "libraries":nullable(count.clone()),"library":maybe,"symbols":nullable(count.clone()),"error":maybe,"status":text,
        "review":nullable(review)}), &[]);
    closed_object_optional(json!({"settings":part_library_settings_object(),"picker":nullable(picker)}), &[])
}
pub(super) fn bom_wire_lines() -> Value {
    let text=json!({"type":"string"});let number=json!({"type":"number"});
    closed_object_optional(json!({"lines":array(closed_object_optional(json!({"id":text,"connectionId":text,"stockPartNumber":text,
        "length":nullable(number.clone()),"margin":number,"mfQty":nullable(number),
        "status":{"enum":["current","routing","cancelled","no-run","rolled-back","routed","missing-endpoint","waypoint-endpoint","same-endpoint","no-segments","no-route","port-reuse","length-short","length-conflict","length-bend","length-invalid"]},"reason":text}),&[]))}), &[])
}
pub(super) fn wire_harness_state() -> Value {
    let text=json!({"type":"string"});let number=json!({"type":"number"});let boolean=json!({"type":"boolean"});
    let strings=array(text.clone());let count=json!({"type":"integer","minimum":0});let side=json!({"enum":["A","B"]});
    let length_value=json!({"type":["number","string"]});
    let connection=closed_object_optional(json!({"id":text,"name":text,"from":text,"to":text,"diameter":number,
        "length":length_value,"bendRadius":length_value}),&["length","bendRadius"]);
    let endpoint=closed_object_optional(json!({"id":text,"port":text,"point":text,"purpose":text,"kind":{"enum":["termination","waypoint"]},"component":text}),&["component"]);
    let segment=closed_object_optional(json!({"id":text,"first_port":text,"first_side":side,"second_port":text,"second_side":side,"length":number,"held_by":text}),&["held_by"]);
    let route=closed_object_optional(json!({"connection_id":text,"feasible":boolean,
        "status":{"enum":["routed","missing-endpoint","waypoint-endpoint","same-endpoint","no-segments","no-route","port-reuse","length-short","length-conflict","length-bend","length-invalid"]},
        "message":text,"length":nullable(number.clone()),"segment_ids":strings,"node_path":strings,"port_ids":strings,
        "set_length":number,"taut_length":number,"slack":number}),&["set_length","taut_length","slack"]);
    let bundle=closed_object_optional(json!({"segment_id":text,"solid_name":text,"wire_count":count,"diameter":number,"length":number,
        "connection_ids":strings,"status":{"enum":["built","bundles-off","tight-bend","build-failed"]},"error":text}),&[]);
    let report=closed_object_optional(json!({"endpoints":array(endpoint),"segments":array(segment),"routes":array(route),"bundles":array(bundle),"segment_problems":strings}),&[]);
    closed_object_optional(json!({"unreadable":nullable(text.clone()),"connections":array(connection),"buildBundles":boolean,"cutMargin":number,"report":nullable(report)}),&[])
}

/// The active editor variants in viewport::ecad::state_json, plus command-only fields.
pub(super) fn ecad_state() -> Value {
    let text=json!({"type":"string"});let number=json!({"type":"number"});let boolean=json!({"type":"boolean"});
    let count=json!({"type":"integer","minimum":0});let integer=json!({"type":"integer"});
    let maybe=nullable(text.clone());let strings=array(text.clone());
    let point=json!({"type":"array","items":integer,"minItems":2,"maxItems":2});
    let pad=closed_object_optional(json!({"number":text,"at":point,"size":point,"shape":{"enum":["Rect","Circle","Oval","RoundRect","Trapezoid","Custom"]},"cornerRadius":count,
        "corners":nullable(count.clone()),"pasteWindows":nullable(json!({"type":"array","items":count,"minItems":2,"maxItems":2})),
        "vias":nullable(closed_object_optional(json!({"grid":{"type":"array","items":count,"minItems":2,"maxItems":2},"tented":boolean}),&[])),
        "side":{"enum":["front","back","both"]},"maskOpen":{"type":"array","items":boolean,"minItems":2,"maxItems":2},"paste":boolean,
        "hole":nullable(point.clone()),
        "zoneConnection":nullable(json!({"enum":["none","thermal","solid","through_hole_thermal"]}))}),
        // The Pads workbench reports a pad's layers, hole and zone connection; the board's pads (shared shape) name only number and place.
        &["size","shape","cornerRadius","corners","pasteWindows","vias","side","maskOpen","paste","hole","zoneConnection"]);
    let common=json!({"target":text,"inStep":boolean,"revision":count,
        "pan":{"type":"array","items":number,"minItems":2,"maxItems":2},"zoom":number,
        "unreadable":maybe,"offender":maybe,"repair":maybe,"tool":text,
        "status":closed_object_optional(json!({"text":text,"at":nullable(point.clone()),"under":maybe}),&[]),
        "outdated":array(closed_object_optional(json!({"reference":text,"part":text}),&[])),
        "popupOpen":boolean,"modalOpen":boolean,"keysReachEditor":boolean});
    let mut symbol=common.clone();symbol["target"]=json!({"const":"symbol"});
    symbol["unitCount"]=count.clone();symbol["gateCount"]=count.clone();
    symbol["pins"]=array(closed_object_optional(json!({"number":text,"name":text,"alternates":strings,"at":point,"end":point,"unit":count,"gate":count}),&[]));
    symbol["graphics"]=array(closed_object_optional(json!({"kind":{"enum":["path","circle","text"]},"points":array(point.clone()),
        "radius":count,"text":text,"size":count,"angle":count}),&["radius","text","size","angle"]));
    symbol["selection"]=nullable(json!({"oneOf":[
        closed_object_optional(json!({"kind":{"const":"pin"},"number":text}),&[]),
        closed_object_optional(json!({"kind":{"const":"graphic"},"index":count}),&[])]}));
    // The multi-selection, oldest first and the primary last.
    let item=|kinds: &[&str]| array(closed_object_optional(json!({"kind":{"enum":kinds},"id":text}),&[]));
    symbol["selected"]=item(&["pin","pin-index","graphic"]);
    let mut pads=common.clone();pads["target"]=json!({"const":"pads"});pads["pads"]=array(pad.clone());
    pads["pinsWithoutPads"]=strings.clone();pads["silk"]=array(array(point.clone()));
    let graphic=closed_object_optional(json!({"layer":{"enum":["F.SilkS","B.SilkS","F.Fab","B.Fab","F.CrtYd","B.CrtYd","F.Paste","B.Paste","F.Mask","B.Mask","F.Cu","B.Cu"]},
        "kind":{"enum":["polyline","arc","circle","text"]},"width":count,"filled":boolean,"points":array(point.clone()),
        "radius":count,"text":text,"height":count,"angle":count,
        "mask":closed_object_optional(json!({"margin":nullable(integer.clone())}),&[])}),&["radius","text","height","angle","mask"]);
    pads["graphics"]=array(graphic.clone());
    pads["selection"]=nullable(json!({"oneOf":[
        closed_object_optional(json!({"kind":{"const":"pad"},"number":text}),&[]),closed_object_optional(json!({"kind":{"const":"silk"},"index":count}),&[]),
        closed_object_optional(json!({"kind":{"const":"graphic"},"index":count}),&[])]}));
    pads["selected"]=item(&["pad","unnumbered-pad","silk","graphic"]);
    let mut sheet=common;sheet["target"]=json!({"enum":["diagram","schematic","pcb"]});
    for key in ["view","kind","labelText","powerNetText","stockPartNumber","textNoteText"] { sheet[key]=text.clone(); }
    sheet["textNoteHeight"]=integer.clone();
    sheet["selection"]=nullable(json!({"oneOf":[
        closed_object_optional(json!({"kind":{"const":"component"},"id":text,"reference":maybe}),&[]),
        closed_object_optional(json!({"kind":{"enum":["wire","label","note"]},"id":text}),&[]),
        closed_object_optional(json!({"kind":{"const":"junction"},"at":point}),&[])]}));
    sheet["selected"]=array(json!({"oneOf":[
        closed_object_optional(json!({"kind":{"const":"component"},"id":text,"reference":maybe}),&[]),
        closed_object_optional(json!({"kind":{"enum":["wire","label","note"]},"id":text}),&[]),
        closed_object_optional(json!({"kind":{"const":"junction"},"at":point}),&[])]}));
    sheet["harnessTools"]=boolean.clone();
    sheet["boardZone"]=nullable(array(point.clone()));
    sheet["subBoards"]=array(closed_object_optional(json!({"occurrence":text,"reference":text,"zone":nullable(array(point.clone())),"parts":strings,"declared":strings}),&[]));
    sheet["components"]=array(closed_object_optional(json!({"id":text,"reference":text,"value":text,"symbol":text,"at":point,"rotation":integer,"mirror":boolean,"excludeFromBom":boolean,"doNotPopulate":boolean,"excludeFromPositionFiles":boolean,"fields":{"type":"object","additionalProperties":text},"pins":count,"offBoard":boolean,"subBoard":maybe,
        "pinFunctions":{"type":"object","additionalProperties":text},"gates":array(closed_object_optional(json!({"gate":count,"name":text,"at":point,"rotation":integer}),&[]))}),&[]));
    sheet["wires"]=array(closed_object_optional(json!({"id":text,"from":maybe,"to":maybe,"connectionId":text,"stockPartNumber":text,"harness":boolean}),&[]));
    sheet["labels"]=array(closed_object_optional(json!({"id":text,"name":text,"at":point,"rotation":integer}),&[]));
    sheet["notes"]=array(closed_object_optional(json!({"kind":{"enum":["text","line","image"]},"id":text,"text":text,"at":point,"angle":integer,
        "height":integer,"width":integer,"horizontal":{"enum":["left","center","right"]},"vertical":{"enum":["top","center","bottom"]},
        "bold":boolean,"italic":boolean,"style":{"enum":["default","solid","dash","dot","dash_dot","dash_dot_dot"]},
        "points":array(point.clone()),"dimensions":{"type":"array","items":count,"minItems":2,"maxItems":2},"scale":number}),
        &["text","at","angle","height","width","horizontal","vertical","bold","italic","style","points","dimensions","scale"]));
    sheet["junctions"]=count.clone();sheet["nets"]=array(closed_object_optional(json!({"name":text,"pins":strings}),&[]));
    sheet["erc"]=closed_object_optional(json!({"run":boolean,"findings":array(closed_object_optional(json!({"severity":text,"kind":text,"message":text,"at":point,"pins":strings,"fix":maybe}),&[])),
        "noConnects":strings,"powerFlags":strings}),&[]);
    let dictionary=json!({"type":"object","additionalProperties":text});
    // A placement's reference or value as printed; a value it keeps no text
    // for is only `visible` and `own`, both false.
    let field_text=closed_object_optional(json!({"at":point,"angle":count,"layer":text,"height":integer,"width":integer,"justify":json!({"enum":["left","centre","right"]}),
        "vertical":json!({"enum":["top","bottom"]}),"visible":boolean,"upright":boolean,"mirrored":boolean,"own":boolean}),&["at","angle","layer","height","width","justify","vertical","upright","mirrored"]);
    // A footprint's own text and a part's other field, each with its look
    // as printed; listed only for a part that has any.
    let printed=|extra:Value|{
        let mut properties=json!({"at":point,"angle":count,"layer":text,"height":integer,"width":integer,"justify":json!({"enum":["left","centre","right"]}),
            "vertical":json!({"enum":["top","bottom"]}),"visible":boolean,"upright":boolean,"mirrored":boolean,"own":boolean});
        properties.as_object_mut().unwrap().extend(extra.as_object().unwrap().clone());
        closed_object_optional(properties,&["vertical"])
    };
    let texts=array(printed(json!({"text":text,"shown":text})));
    let fields=array(printed(json!({"name":text,"value":text})));
    sheet["board"]=closed_object_optional(json!({"layers":count,"placements":array(closed_object_optional(json!({"reference":maybe,"at":point,"bottom":boolean,"pads":array(pad),
        "referenceText":field_text.clone(),"valueText":field_text,"texts":texts,"fields":fields}),&["texts","fields"])),
        "tracks":count,"trackPaths":array(closed_object_optional(json!({"net":maybe,"layer":count,"width":integer,"points":array(point.clone())}),&[])),"vias":count,
        "zones":array(closed_object_optional(json!({"net":text,"layer":count,"outline":array(point.clone()),"pieces":count,"holes":count,"vertices":count,"area":number,
            "padConnection":json!({"enum":["through_hole","every","solid"]}),"spokes":nullable(array(closed_object_optional(json!({"pad":text,"spokes":count}),&[])))}),&[])),"zonesStale":boolean,
        "unrouted":closed_object_optional(json!({"count":count,"byNet":{"type":"object","additionalProperties":count.clone()},
            "connections":array(closed_object_optional(json!({"net":text,"from":point.clone(),"to":point.clone()}),&[]))}),&[]),
        "ruleAreas":array(closed_object_optional(json!({"name":text,"layers":array(count.clone()),"outline":array(point.clone()),"keepsOut":strings}),&[])),
        "netClasses":array(closed_object_optional(json!({"name":text,"clearance":integer,"trackWidth":integer,"viaDiameter":integer,"viaDrill":integer,"patterns":strings,"nets":strings}),&[])),
        "netClassOf":dictionary,"netClassAssigned":dictionary,"netClassNet":maybe,
        "findings":nullable(array(closed_object_optional(json!({"kind":text,"message":text,"at":point}),&[]))),"selectedZone":nullable(count.clone()),"drawings":array(graphic),"selectedDrawing":nullable(count.clone()),"cutouts":array(array(point.clone())),"selectedCutout":nullable(count.clone()),
        "selectedPad":nullable(closed_object_optional(json!({"reference":maybe,"number":text}),&[])),
        "selectedSilk":nullable(closed_object_optional(json!({"reference":maybe,"index":count}),&[])),"message":text,
        "selectedItems":item(&["part","pad","silk","reference","value","track","via","zone","drawing","cutout"])}),&[]);
    json!({"type":"object","oneOf":[closed_object_optional(json!({"target":{"type":"null"}}),&[]),closed_object_optional(symbol,&[]),closed_object_optional(pads,&[]),closed_object_optional(sheet,&[])]})
}
