"""Generate a two-piece LCD enclosure from the supplied DM_TFT-V1.1 STEP.

Requires CadQuery 2.6.x. Dimensions are in millimeters.
Run with --source PATH if the reference STEP is stored elsewhere.
"""

import argparse
import hashlib
import json
from pathlib import Path

import cadquery as cq


PARAMETERS = {
    "board_clearance": 0.50,
    "outer_margin": 6.00,
    "outer_corner_radius": 6.00,
    "top_edge_radius": 1.50,
    "roof_curve_start": 5.00,
    "roof_curve_end_from_board_end": 8.10,
    "bottom_wall": 2.00,
    "bottom_component_clearance": 0.80,
    "split_height": 2.00,
    "glass_clearance": 0.50,
    "window_clearance": 0.35,
    "front_wall": 1.80,
    "button_clearance": 1.20,
    "button_roof_wall": 2.00,
    "case_screw_clearance_diameter": 2.40,
    "case_head_diameter": 4.40,
    "case_head_depth": 1.60,
    "nut_pocket_across_flats": 4.30,
    "nut_pocket_depth": 2.40,
    "pcb_support_radius": 2.30,
    "pcb_pilot_diameter": 1.70,
    "wire_exit_width": 18.00,
}


def bounds(shape):
    box = shape.BoundingBox()
    return {
        "xmin": box.xmin, "xmax": box.xmax,
        "ymin": box.ymin, "ymax": box.ymax,
        "zmin": box.zmin, "zmax": box.zmax,
        "length": box.xlen, "width": box.ylen, "height": box.zlen,
    }


def rounded_prism(xmin, xmax, ymin, ymax, zmin, zmax, radius):
    return (
        cq.Workplane("XY")
        .box(xmax - xmin, ymax - ymin, zmax - zmin, centered=(True, True, False))
        .edges("|Z").fillet(radius)
        .translate(((xmin + xmax) / 2, (ymin + ymax) / 2, zmin))
    )


def cylinder(x, y, bottom, top, diameter):
    return cq.Workplane("XY").circle(diameter / 2).extrude(top - bottom).translate((x, y, bottom))


def unique_solids(solids):
    result = []
    seen = set()
    for solid in solids:
        box = solid.BoundingBox()
        center = solid.Center()
        signature = tuple(round(value, 5) for value in (
            box.xmin, box.xmax, box.ymin, box.ymax, box.zmin, box.zmax,
            solid.Volume(), solid.Area(), center.x, center.y, center.z,
        ))
        if signature not in seen:
            seen.add(signature)
            result.append(solid)
    return result


def load_reference(path):
    solids = unique_solids(cq.importers.importStep(str(path)).solids().vals())
    pcb = max(
        (solid for solid in solids if solid.BoundingBox().zlen < 2.0),
        key=lambda solid: solid.Volume(),
    )
    board_box = pcb.BoundingBox()
    translation = (board_box.ymax, -board_box.xmin, -board_box.zmin)
    normalized = [solid.rotate((0, 0, 0), (0, 0, 1), 90).translate(translation) for solid in solids]
    pcb_index = solids.index(pcb)
    glass = next(
        solid for solid in normalized
        if abs(solid.BoundingBox().xlen - 34.0) < 0.05
        and abs(solid.BoundingBox().ylen - 30.0) < 0.05
        and abs(solid.BoundingBox().zlen - 0.75) < 0.02
    )
    return normalized, normalized[pcb_index], glass


def generate(source, output):
    output.mkdir(parents=True, exist_ok=True)
    p = PARAMETERS
    reference, pcb, glass = load_reference(source)
    board = bounds(pcb)
    glass_box = bounds(glass)
    all_reference = cq.Compound.makeCompound(reference)
    reference_box = bounds(all_reference)
    split = p["split_height"]
    floor_top = reference_box["zmin"] - p["bottom_component_clearance"]
    floor_bottom = floor_top - p["bottom_wall"]
    glass_top = max(
        bounds(solid)["zmax"] for solid in reference
        if solid.BoundingBox().xlen > 25 and solid.BoundingBox().ylen > 25
    )
    low_ceiling = glass_top + p["glass_clearance"]
    low_roof = low_ceiling + p["front_wall"]
    high_ceiling = reference_box["zmax"] + p["button_clearance"]
    high_roof = high_ceiling + p["button_roof_wall"]
    outer = (-p["outer_margin"], board["length"] + p["outer_margin"],
             -p["outer_margin"], board["width"] + p["outer_margin"])
    gap = p["board_clearance"]
    inner = (-gap, board["length"] + gap, -gap, board["width"] + gap)

    def outer_body(bottom, top):
        return rounded_prism(*outer, bottom, top, p["outer_corner_radius"])

    back = outer_body(floor_bottom, split)
    back = back.cut(rounded_prism(*inner, floor_top, split + 1, 2.0))

    # The existing two PCB mounting holes are at (+/-13, -8.8) in the source XY plane.
    # After normalization they lie beside the button, one near each long edge.
    holes = [(board["length"] - 2.185999938965, board["width"] / 2 + side * 13.0)
             for side in (-1, 1)]
    for x, y in holes:
        back = back.union(cylinder(x, y, floor_top, 0, p["pcb_support_radius"] * 2))
        back = back.cut(cylinder(x, y, floor_top + 0.5, 1, p["pcb_pilot_diameter"]))
    for y in (3.0, board["width"] - 3.0):
        back = back.union(cylinder(4.0, y, floor_top, 0, 2.6))

    # The exit is open to the split line, so the wire can be laid into the rear tray.
    wire_bottom = reference_box["zmin"] - 0.6
    wire_slot = (
        cq.Workplane("XY")
        .box(14, p["wire_exit_width"], split - wire_bottom + 1,
             centered=(False, True, False))
        .translate((outer[0] - 1, board["width"] / 2, wire_bottom))
    )
    back = back.cut(wire_slot)

    # A single smooth roof grows along the body instead of adding a local raised hood.
    # Cubic Bezier end tangents are horizontal, matching the flat ends without a step.
    curve_start = p["roof_curve_start"]
    curve_end = board["length"] - p["roof_curve_end_from_board_end"]
    curve_span = curve_end - curve_start
    roof_profile = (
        cq.Workplane("XZ", origin=(0, outer[3] + 1, 0))
        .moveTo(outer[0] - 1, split)
        .lineTo(outer[0] - 1, low_roof).lineTo(curve_start, low_roof)
        .bezier([(curve_start + curve_span / 3, low_roof),
                 (curve_end - curve_span / 3, high_roof),
                 (curve_end, high_roof)], includeCurrent=True)
        .lineTo(outer[1] + 1, high_roof).lineTo(outer[1] + 1, split)
        .close().extrude(outer[3] - outer[2] + 2)
    )
    front = roof_profile.intersect(outer_body(split, high_roof + 1)).clean()
    # Round only the outside roof rim, leaving the mating plane and aperture precise.
    roof_edges = []
    for edge in front.val().Edges():
        eb = edge.BoundingBox()
        if eb.zmin > split + 0.01 and (
            eb.ylen < 2 * p["outer_corner_radius"] + 0.1
            or eb.xmin < outer[0] + 0.01 or eb.xmax > outer[1] - 0.01
        ):
            roof_edges.append(edge)
    front = front.newObject(roof_edges).fillet(p["top_edge_radius"])

    # Keep the validated internal clearance envelope underneath the new outer roof.
    slope_start = glass_box["xmax"] + 1.15
    slope_end = board["length"] - 8.10

    cavity_profile = [(inner[0] - 1, split - 1), (inner[0] - 1, low_ceiling),
                      (slope_start + 1.2, low_ceiling), (slope_end + 0.5, high_ceiling),
                      (inner[1] + 1, high_ceiling), (inner[1] + 1, split - 1)]
    cavity = (cq.Workplane("XZ", origin=(0, inner[3] + 1, 0))
              .polyline(cavity_profile).close().extrude(inner[3] - inner[2] + 2))
    cavity = cavity.intersect(rounded_prism(*inner, split - 1, high_roof + 1, 2.0))
    front = front.cut(cavity)

    # Follow the actual glass outline rather than inferring its corner shape from a photograph.
    glass_face = max(
        (face for face in glass.Faces() if face.normalAt().z > 0.99),
        key=lambda face: face.Area(),
    )
    aperture_wire = glass_face.outerWire().offset2D(p["window_clearance"])[0]
    aperture_wire = aperture_wire.translate((0, 0, split - 2 - aperture_wire.BoundingBox().zmin))
    aperture = cq.Solid.extrudeLinear(aperture_wire, [], cq.Vector(0, 0, high_roof + 5))
    front = front.cut(aperture)

    screw_locations = [(outer[0] + 4, outer[2] + 4), (outer[0] + 4, outer[3] - 4),
                       (outer[1] - 4, outer[2] + 4), (outer[1] - 4, outer[3] - 4)]
    for x, y in screw_locations:
        back = back.cut(cylinder(x, y, floor_bottom - 1, split + 1, p["case_screw_clearance_diameter"]))
        back = back.cut(cylinder(x, y, floor_bottom - 1,
                                 floor_bottom + p["case_head_depth"], p["case_head_diameter"]))
        nut_diameter = p["nut_pocket_across_flats"] / 0.8660254037844386
        nut_pocket = (cq.Workplane("XY").polygon(6, nut_diameter)
                      .extrude(p["nut_pocket_depth"] + 0.01).translate((x, y, split - 0.01)))
        front = front.cut(nut_pocket)
        front = front.cut(cylinder(x, y, split - 0.1,
                                   split + p["nut_pocket_depth"] + 0.6,
                                   p["case_screw_clearance_diameter"]))

    front = front.clean()
    back = back.clean()
    for name, part in (("front_cover", front), ("rear_tray", back)):
        if not part.val().isValid() or len(part.solids().vals()) != 1:
            raise RuntimeError(f"{name} must be a valid single solid")

    collisions = []
    for name, part in (("front_cover", front), ("rear_tray", back)):
        for index, solid in enumerate(reference):
            overlap = part.val().intersect(solid).Volume()
            if overlap > 1e-5:
                collisions.append({"part": name, "reference_solid": index, "overlap_mm3": overlap,
                                   "reference_bounds": bounds(solid)})
    pair_overlap = front.val().intersect(back.val()).Volume()
    report = {
        "source_step": str(source.resolve()),
        "source_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
        "units": "mm", "parameters": p, "board": board, "glass": glass_box,
        "reference_envelope": reference_box, "front": bounds(front.val()), "back": bounds(back.val()),
        "pcb_mounting_centers": holes, "case_screw_centers": screw_locations,
        "wire_exit_height": split - wire_bottom,
        "front_rear_overlap_mm3": pair_overlap, "reference_collisions": collisions,
        "minimum_button_top_clearance": high_ceiling - reference_box["zmax"],
        "outer_roof": {"type": "cubic_bezier", "start_x": curve_start,
                       "end_x": curve_end, "start_z": low_roof, "end_z": high_roof,
                       "horizontal_end_tangents": True},
    }
    (output / "fit_check.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    if collisions or pair_overlap > 1e-5:
        raise RuntimeError("Interference detected; inspect fit_check.json before exporting")

    for name, part in (("front_cover", front), ("rear_tray", back)):
        cq.exporters.export(part, str(output / f"{name}.step"))
        print_part = part.translate((0, 0, -part.val().BoundingBox().zmin))
        cq.exporters.export(print_part, str(output / f"{name}.stl"), tolerance=0.03, angularTolerance=0.12)

    assembly = cq.Assembly(name="lcd_enclosure")
    assembly.add(back, name="rear_tray", color=cq.Color(0.12, 0.13, 0.14))
    assembly.add(all_reference, name="reference_lcd_module", color=cq.Color(0.08, 0.16, 0.12))
    assembly.add(front, name="front_cover", color=cq.Color(0.06, 0.07, 0.08))
    assembly.save(str(output / "lcd_enclosure_assembly.step"))
    print(json.dumps({"board_mm": board, "front_mm": bounds(front.val()),
                      "rear_mm": bounds(back.val()), "collisions": len(collisions)}, indent=2))
    return front, back, reference, report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=Path.home() / "Desktop" / "DM_TFT-V1.1.step")
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parent)
    args = parser.parse_args()
    generate(args.source, args.output)
