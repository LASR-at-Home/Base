"""Skill selector → refiner → planner pipeline."""

import json
import re
import time

from GPSR.prompts import (
    ANNOUNCE_PLAN_PROMPT,
    CLOUD_PLANNER_PROMPT,
    PLANNER_PROMPT,
    SKILL_REFINER_PROMPT,
    SKILL_SELECTOR_PROMPT,
    TRANSCRIPTION_CLEANER_PROMPT,
    parse_json as _parse_json,
)
from GPSR.world import (
    format_objects,
    format_people,
    selected_skill_lines,
    placeable_locations,
    sublocation_rooms,
)


class SkillSelectorError(Exception):
    """Stage 1 failed — no plan available."""


GESTURE_PATTERNS = [
    (r"rais\w*( their| his| her| the)? left", "raising_left_arm"),
    (r"rais\w*( their| his| her| the)? right", "raising_right_arm"),
    (r"point\w*( to)?( the)? left", "pointing_left"),
    (r"point\w*( to)?( the)? right", "pointing_right"),
    (r"\bwav", "waving"),
    (r"\bsitting\b|\bseated\b", "sitting"),
    (r"\bstanding\b", "standing"),
    (r"\blying\b|\blaying\b", "lying_down"),
]

OPERATOR_NAMES = ("", "operator", "me", "you")


def gesture_from_text(text: str) -> str:
    """Gesture / pose named in free text ("the person waving" -> "waving"), "" if none."""
    text = str(text or "").lower()
    for pattern, gesture in GESTURE_PATTERNS:
        if re.search(pattern, text):
            return gesture
    return ""


def _go_to(location: str) -> dict:
    return {"skill": "go_to_location", "args": {"location": location}}


def _last_location(steps: list):
    for step in reversed(steps):
        if step.get("skill") == "go_to_location":
            return step.get("args", {}).get("location")
    return None


def apply_simple_rules(steps: list, command: str = "") -> list:
    """Deterministic fixes for the small planner's common mistakes.

    1. A picked-up object must be delivered: add give_to_person(operator) if the plan
       has no give_to_person / place_object.
    2. Drop a go_to_location to the place the previous step already went to.
    3. find_person without name / gesture / clothes: take the gesture from the command
       ("find the person waving" -> gesture=waving).
    4. guide_person never names the operator (the operator is not the one guided).
    5. find_object straight before count_objects of the same object is redundant.
    6. Handing over to the operator happens at the instruction point.
    """
    steps = [
        {"skill": s.get("skill"), "args": dict(s.get("args") or {})} for s in steps
    ]
    skills = [s["skill"] for s in steps]
    if "pick_up" in skills and not {"give_to_person", "place_object"} & set(skills):
        steps.append({"skill": "give_to_person", "args": {"person": "operator"}})

    gesture = gesture_from_text(command)
    out = []
    for step in steps:
        skill, args = step["skill"], step["args"]
        prev = out[-1] if out else None

        if (
            skill == "go_to_location"
            and prev
            and prev["skill"] == "go_to_location"
            and prev["args"].get("location") == args.get("location")
        ):
            continue
        if skill == "find_person" and gesture:
            if not any(args.get(k) for k in ("name", "gesture", "pose", "clothes")):
                args["gesture"] = gesture
        if (
            skill == "guide_person"
            and str(args.get("name", "")).lower() in OPERATOR_NAMES
        ):
            args.pop("name", None)
        if (
            skill == "count_objects"
            and prev
            and prev["skill"] == "find_object"
            and prev["args"].get("object") == args.get("object")
        ):
            out.pop()
        if (
            skill == "give_to_person"
            and str(args.get("person", "")).lower() in OPERATOR_NAMES
            and not (prev and prev["skill"] == "find_person")
            and _last_location(out) != "instruction point"
        ):
            out.append(_go_to("instruction point"))
        out.append(step)
    return out


PLAN_FAILED_TOKEN = "PLAN_FAILED"


def _fail_safe(reason: str = "") -> dict:
    return {
        "skill": "say",
        "skill_args": {"text": PLAN_FAILED_TOKEN},
        "plan_description": reason or "planning failed",
        "steps": [{"skill": "say", "args": {"text": PLAN_FAILED_TOKEN}}],
    }


def clean_transcription(backend, world: dict, raw_text: str) -> tuple[str, str]:
    """Stage 0: strip preamble noise before the actual command. Returns (cleaned, original)."""
    try:
        raw = backend.query_json(
            TRANSCRIPTION_CLEANER_PROMPT.format(
                transcription=json.dumps(raw_text),
            )
        )
        cleaned = _parse_json(raw).get("cleaned", raw_text).strip()
        if not cleaned:
            cleaned = raw_text
    except Exception:
        cleaned = raw_text
    return cleaned, raw_text


def run_planner(backend, world: dict, command: str) -> dict:
    """Run the full pipeline using a backend with query_json()."""
    t0 = time.perf_counter()
    command = command.strip()
    # Retrive skill lines from world
    skill_lines = world["skill_lines"]
    try:
        raw = backend.query_json(
            SKILL_SELECTOR_PROMPT.format(skill_lines=skill_lines, command=command),
        )
        selection = _parse_json(raw)
    except Exception as e:
        raise SkillSelectorError(str(e)) from e

    can_do = selection.get("can_do", True)
    reason = selection.get("reason", "")
    skills = selection.get("selected_skills", [])

    # If the command cannot be done, return a fail safe USE LLM TO DECIDE IF THE COMMAND CAN BE DONE
    if not can_do:
        result = _fail_safe(reason)
        result["elapsed_sec"] = round(time.perf_counter() - t0, 2)
        return result
    # Correct the skills using the LLM making sure that the skills respect the rules and respect the style
    try:
        raw = backend.query_json(
            SKILL_REFINER_PROMPT.format(
                command=command,
                selected_skills=json.dumps(skills),
            ),
        )
        refined = _parse_json(raw)
        skills = refined.get("refined_skills", skills)
    except Exception:
        pass

    try:
        placement = world.get("placement_locations") or placeable_locations(
            world["locations"]
        )
        raw = backend.query_json(
            PLANNER_PROMPT.format(
                general_knowledge=world["general_knowledge"],
                selected_skill_lines=selected_skill_lines(skills, skill_lines),
                selected_skill_names=", ".join(skills),
                locations=", ".join(world["locations"].keys()) or "none",
                placement_locations=", ".join(placement) or "none",
                objects=format_objects(
                    world["objects"],
                    world.get("sublocation_rooms")
                    or sublocation_rooms(world["locations"]),
                ),
                people=format_people(world["people"]),
                command=command,
            ),
        )
        parsed = _parse_json(raw)
        steps = parsed.get("steps", [])
        plan_description = parsed.get("plan_description", "")
        if not steps:
            raise ValueError("empty steps")
        steps = apply_simple_rules(steps, command)
    except Exception:
        result = _fail_safe()
        result["elapsed_sec"] = round(time.perf_counter() - t0, 2)
        return result

    return {
        "skill": steps[0]["skill"],
        "skill_args": steps[0].get("args", {}),
        "plan_description": plan_description,
        "steps": steps,
        "elapsed_sec": round(time.perf_counter() - t0, 2),
    }


def run_cloud_planner(backend, world: dict, command: str) -> dict:
    """Single-call cloud planner: selector + refiner + planner + announce in one LLM call."""
    t0 = time.perf_counter()
    command = command.strip()
    placement = world.get("placement_locations") or placeable_locations(
        world["locations"]
    )
    try:
        raw = backend.query_json(
            CLOUD_PLANNER_PROMPT.format(
                general_knowledge=world["general_knowledge"],
                skill_lines=world["skill_lines"],
                locations=", ".join(world["locations"].keys()) or "none",
                placement_locations=", ".join(placement) or "none",
                objects=format_objects(
                    world["objects"],
                    world.get("sublocation_rooms")
                    or sublocation_rooms(world["locations"]),
                ),
                people=format_people(world["people"]),
                command=command,
            )
        )
        parsed = _parse_json(raw)
    except Exception as e:
        raise SkillSelectorError(str(e)) from e

    if not parsed.get("can_do", True):
        result = _fail_safe(parsed.get("reason", ""))
        result["elapsed_sec"] = round(time.perf_counter() - t0, 2)
        return result

    steps = parsed.get("steps", [])
    announcement = parsed.get("announcement", "")

    if not steps:
        result = _fail_safe()
        result["elapsed_sec"] = round(time.perf_counter() - t0, 2)
        return result

    steps = apply_simple_rules(steps, command)

    if announcement:
        steps = [{"skill": "say", "args": {"text": announcement}}] + steps

    return {
        "skill": steps[0]["skill"],
        "skill_args": steps[0].get("args", {}),
        "plan_description": announcement,
        "steps": steps,
        "elapsed_sec": round(time.perf_counter() - t0, 2),
    }


def run_announce(backend, command: str, plan_description: str, steps: list) -> str:
    """One LLM call: turn a plan into a spoken announcement sentence."""
    steps_json = json.dumps(steps).replace("'", "")
    raw = backend.query_json(
        ANNOUNCE_PLAN_PROMPT.format(
            command=command,
            plan_description=plan_description,
            steps_json=steps_json,
        ),
    )
    parsed = _parse_json(raw)
    return (parsed.get("announcement") or "").strip()
