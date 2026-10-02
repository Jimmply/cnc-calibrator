"""Enumerate the G-code that would be sent to the machine — no serial, no motion.

Useful for reviewing exactly what a calibration run will do before touching real
hardware. The plan is a linear list of G-code lines (real commands), plus
``#``-prefixed comment lines that mark element boundaries and operator waits.
"""

from __future__ import annotations

from calibrator import Element, EncoderConfig, MachineConfig


def plan(machine: MachineConfig, elements: list[Element],
         encoder_config: EncoderConfig | None = None) -> list[str]:
    """Return the ordered list of lines that a real run would send + operational notes."""
    encoder_config = encoder_config or EncoderConfig(enabled=False)
    lines: list[str] = []

    lines.append("# --- wake sequence (\\r\\n\\r\\n) ---")
    lines.extend(f"# init: {g}" for g in machine.init_gcode)
    lines.extend(machine.init_gcode)
    if machine.home_first:
        lines.append("# home before any XY motion")
        lines.append("$H")

    for i, element in enumerate(elements, start=1):
        lines.append("")
        lines.append(f"# === element {i}/{len(elements)}: {element.name} "
                     f"target=({element.target_x_mm:.3f}, {element.target_y_mm:.3f}) ===")
        lines.append(f"G0 Z{machine.safe_z:.3f}")
        lines.append(f"G1 F{machine.feed_rate:.0f} "
                     f"X{element.target_x_mm:.3f} Y{element.target_y_mm:.3f}")

        if encoder_config.enabled:
            lines.append(f"# encoder read + tolerance check "
                         f"(tol={encoder_config.tolerance_mm} mm, "
                         f"max_retries={encoder_config.max_retries})")

        if element.fix_command:
            lines.append(f"{element.fix_command}   # fix action")

        if element.wait_for_operator:
            lines.append("# (waits for operator to press ENTER)")

    if machine.return_to_origin:
        lines.append("")
        lines.append("# return to origin")
        lines.append(f"G0 F{machine.travel_feed_rate:.0f} X0.000 Y0.000")

    return lines
