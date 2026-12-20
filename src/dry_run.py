"""Enumerate the G-code that would be sent to the machine — no serial, no motion.

Useful for reviewing exactly what a calibration run will do before touching real
hardware. The plan is a linear list of G-code lines (real commands), plus
``#``-prefixed comment lines that mark element boundaries and operator waits.
It uses the same formatting helpers as the calibrator, so the plan matches what
a real run sends.
"""

from __future__ import annotations

from calibrator import (
    Element,
    EncoderConfig,
    MachineConfig,
    backoff_point,
    gcode_move_xy,
    gcode_safe_z,
)

SYNC_LINE = "G4 P0.01   # wait for motion to finish, then read position"


def plan(
    machine: MachineConfig, elements: list[Element], encoder_config: EncoderConfig | None = None
) -> list[str]:
    """Return the ordered list of lines that a real run would send + operational notes."""
    encoder_config = encoder_config or EncoderConfig(enabled=False)
    lines: list[str] = []

    lines.append("# --- wake sequence (\\r\\n\\r\\n) ---")
    if machine.home_first:
        lines.append("# home first: GRBL with homing enabled rejects G-code until $H")
        lines.append("$H")
    lines.extend(machine.init_gcode)

    for i, element in enumerate(elements, start=1):
        lines.append("")
        lines.append(
            f"# === element {i}/{len(elements)}: {element.name} "
            f"target=({element.target_x_mm:.3f}, {element.target_y_mm:.3f}) ==="
        )
        lines.append(gcode_safe_z(machine))
        lines.append(gcode_move_xy(machine, element.target_x_mm, element.target_y_mm, travel=False))
        lines.append(SYNC_LINE)

        if encoder_config.enabled:
            lines.append(f"# encoder read + tolerance check (tol={encoder_config.tolerance_mm} mm)")
            if encoder_config.max_retries:
                bx, by = backoff_point(element, encoder_config.retry_backoff_mm)
                lines.append(
                    f"#   if out of tolerance, up to {encoder_config.max_retries}x: "
                    f"back off to ({bx:.3f}, {by:.3f}), re-approach, re-check"
                )
            lines.append(f"#   then: {encoder_config.action_on_out_of_tolerance}")

        if element.fix_command:
            lines.append(f"{element.fix_command}   # fix action")

        if element.wait_for_operator:
            lines.append("# (waits for operator to press ENTER)")

    if machine.return_to_origin:
        lines.append("")
        lines.append("# return to origin")
        lines.append(gcode_safe_z(machine))
        lines.append(gcode_move_xy(machine, 0.0, 0.0, travel=True))
        lines.append(SYNC_LINE)

    return lines
