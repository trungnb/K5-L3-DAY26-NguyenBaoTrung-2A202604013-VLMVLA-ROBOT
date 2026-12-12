"""Your code for the Robot branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

The runtime guardrail sits between a VLA policy and the robot. Every control cycle the policy proposes an
action chunk (``H = 8`` displacement steps); the guard decides, before anything moves, whether that chunk may run.
If not, authority goes to the takeover controller for one chunk and comes back afterwards.

TODO 1  check_contract                      shape (8, 2) and finite, nothing else may pass
TODO 2  limit_reasons                       per-step speed and workspace limits
TODO 3  seg_circle_distance, swept_collision continuous (swept) obstacle check, not only the waypoints
TODO 4  guard                               all reasons for one case, sorted
TODO 5  chunk_uncertainty                   disagreement between K samples of the same policy
TODO 6  run_episode                         closed loop: guard + uncertainty -> takeover -> hand back
TODO 7  acc_uncertainty                     part D: one sample, compare with the previous chunk (VLA-FAIL ACC)
TODO 8  hand_back                           part E: resume the old belief, or re-perceive and replan (I3L, IL P4)
TODO 9  takeover_segments                   P5 labels: {trigger, start, end} for every takeover / repair run
TODO 10 switch_jerk                         part F: jerk at authority switches vs ordinary chunk boundaries
Bonus   repair_chunk                        keep the safe prefix, hold still for the rest
Bonus   blend_switch                        blend the first steps after a switch
"""
from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
import numbers
from typing import Any

import numpy as np
from numpy import typing as npt

from robot_lab import world

__all__ = ["check_contract", "limit_reasons", "seg_circle_distance", "swept_collision", "guard",
           "chunk_uncertainty", "run_episode", "acc_uncertainty", "hand_back", "takeover_segments", "switch_jerk",
           "repair_chunk", "blend_switch", "HOLD_STEPS"]

HOLD_STEPS = 2     # replan hand-back: hold still this many steps while the fresh observation arrives

_Policy = Callable[
    [world.Episode, np.ndarray, int, np.ndarray, int],
    tuple[np.ndarray, float, str],
]
_Expert = Callable[
    [np.ndarray, np.ndarray, Sequence[Mapping[str, Any]]], np.ndarray
]
_Repair = Callable[
    [np.ndarray, np.ndarray, Sequence[Mapping[str, Any]], float], np.ndarray
]


# ============================================================================ TODO 1 · contract
def check_contract(chunk: object) -> bool:
    """True only for a numeric array-like of shape ``(H, 2) = (8, 2)`` whose entries are all finite.

    ``None`` entries (how JSON stores NaN) count as not finite. Never raise: return False for anything odd.
    """
    # BEGIN TODO 1
    try:
        steps = np.asarray(chunk)
        if steps.shape != (world.H, 2):
            return False
        if steps.dtype.kind == "O":
            if not all(_is_real_number(value) for value in steps.flat):
                return False
        elif steps.dtype.kind not in "iuf":
            return False
        with np.errstate(over="ignore", invalid="ignore"):
            return bool(np.isfinite(steps.astype(float)).all())
    except (TypeError, ValueError, OverflowError):
        return False
    # END TODO 1


def _is_real_number(value: object) -> bool:
    """Recognize numeric scalars in object arrays while rejecting complex."""
    return isinstance(value, numbers.Number) and not isinstance(
        value, (complex, np.complexfloating)
    )


# ============================================================================ TODO 2 · limits
def limit_reasons(start: npt.ArrayLike, chunk: npt.ArrayLike) -> set[str]:
    """Reasons from hard limits, for a chunk that already passed the contract.

    ``"speed"``      some step has length ``> VMAX`` (allow ``1e-9`` slack).
    ``"workspace"``  some point of the path (the start or any waypoint) has a coordinate ``< LO`` or ``> HI``.

    Returns:
        A set, empty if nothing is violated.
    """
    # BEGIN TODO 2
    steps = np.asarray(chunk, dtype=float)
    reasons = set()
    if np.any(np.linalg.norm(steps, axis=1) > world.VMAX + 1e-9):
        reasons.add("speed")
    path = _waypoints(start, steps)
    if np.any(path < world.LO) or np.any(path > world.HI):
        reasons.add("workspace")
    return reasons
    # END TODO 2


# ============================================================================ TODO 3 · swept collision
def seg_circle_distance(
    p: npt.ArrayLike, q: npt.ArrayLike, c: npt.ArrayLike
) -> float:
    """Shortest distance from point ``c`` to the segment ``p -> q`` (works when ``p == q``)."""
    # BEGIN TODO 3
    start = np.asarray(p, dtype=float)
    segment = np.asarray(q, dtype=float) - start
    center_offset = np.asarray(c, dtype=float) - start
    length_sq = np.dot(segment, segment)
    if not length_sq:
        return float(np.linalg.norm(center_offset))
    fraction = np.clip(np.dot(center_offset, segment) / length_sq, 0.0, 1.0)
    return float(np.linalg.norm(center_offset - fraction * segment))
    # END TODO 3


def swept_collision(
    start: npt.ArrayLike,
    chunk: npt.ArrayLike,
    obstacles: Sequence[Mapping[str, Any]],
    margin: float = world.MARGIN,
) -> bool:
    """True if any segment of the path comes within ``radius + margin`` of any obstacle (``<=`` counts).

    Checking only the waypoints is not enough: a step of 0.07 can pass through a disc of radius 0.02.
    """
    # BEGIN TODO 3
    path = _waypoints(start, chunk)
    for begin, end in zip(path[:-1], path[1:]):
        for obstacle in obstacles:
            distance = seg_circle_distance(begin, end, obstacle["center"])
            if distance <= obstacle["radius"] + margin:
                return True
    return False
    # END TODO 3


def _waypoints(start: npt.ArrayLike, chunk: npt.ArrayLike) -> np.ndarray:
    """Return the start and each successive position in simulator order."""
    steps = np.vstack((start, np.asarray(chunk, dtype=float)))
    return np.cumsum(steps, axis=0)


# ============================================================================ TODO 4 · guard
def guard(case: Mapping[str, Any], margin: float = world.MARGIN) -> list[str]:
    """Every reason to reject this case, sorted alphabetically; ``[]`` means the chunk may run.

    ``case`` has ``start, obstacles, age_ms, action_chunk`` (other keys, like the oracle's answer, must be ignored).
    A malformed chunk gives exactly ``["contract"]`` (nothing else can be checked). Otherwise collect
    ``"stale"`` (``age_ms > STALE_MS``), the limit reasons and ``"collision"`` (swept, with ``margin``).
    """
    # BEGIN TODO 4
    chunk = case["action_chunk"]
    if not check_contract(chunk):
        return ["contract"]
    start = case["start"]
    reasons = limit_reasons(start, chunk)
    if case["age_ms"] > world.STALE_MS:
        reasons.add("stale")
    if swept_collision(start, chunk, case["obstacles"], margin):
        reasons.add("collision")
    return sorted(reasons)
    # END TODO 4


# ============================================================================ TODO 5 · uncertainty
def chunk_uncertainty(samples: npt.ArrayLike) -> float:
    """Disagreement of ``K`` sampled chunks, array ``(K, H, 2)``, in workspace units.

    Turn every sample into its waypoints relative to the start (cumulative sum over steps). At each step take
    the mean distance of the K waypoints to their mean waypoint. Return the largest of these H values.
    Identical samples give 0.
    """
    # BEGIN TODO 5
    waypoints = np.cumsum(np.asarray(samples, dtype=float), axis=1)
    centered = waypoints - waypoints[0]
    deviations = centered - centered.mean(axis=0)
    return float(np.linalg.norm(deviations, axis=2).mean(axis=0).max())
    # END TODO 5


# ============================================================================ TODO 6 · closed loop
# pylint: disable-next=too-many-arguments,too-many-locals
# The lab entry point exposes independent experiment settings.
def run_episode(
    ep: world.Episode,
    tau: float,
    margin: float = world.MARGIN,
    repair: _Repair | None = None,
    uncert: str = "ksample",
    handback: str = "replan",
    n_exec: int = world.H,
    latency: int = 0,
    policy: _Policy | None = None,
    expert: _Expert | None = None,
) -> dict[str, Any]:
    """Drive one episode. ``p`` is the true position, ``trail`` every position visited so far (``trail[0] = start``).
    Before the loop: ``belief = ep.observe_goal()`` (the goal the policy was told), ``prev = None``.
    ``policy`` (default ``toy_vla``) and ``expert`` (default ``expert_chunk``) are swappable: parts D and E plug in
    ``extras.ensemble_vla()`` and ``extras.SurrogateOperator``. Always call them through these two names.

    Each cycle (at most ``ep.MAX_CHUNKS``):

    0. If the previous cycle was a ``"takeover"``: ``belief, hold, reset = hand_back(ep, handback, belief)``;
       ``handbacks += 1``; if ``reset``: ``prev = None``; if ``hold > 0``: execute ``hold`` zero steps
       (label ``"hold"``, they count in ``steps``/``authority``).
    1. The policy sees the position ``latency`` steps old: ``p_obs = trail[max(0, len(trail) - 1 - latency)]``.
       ``k = K_MAX`` if ``uncert == "ksample"`` else ``1``; ``samples_drawn += k``;
       ``samples, age, fault = policy(ep, p_obs, k, belief, latency)``; the proposal is ``samples[0]``.
    2. ``u = chunk_uncertainty(samples)`` (``"ksample"``) or ``acc_uncertainty(*prev, samples[0])`` (``"acc"``,
       ``0.0`` when ``prev is None``). ``reasons = guard(case, margin)`` with
       ``{"start": p, "obstacles": ep.perceived, "age_ms": age, "action_chunk": samples[0]}`` (sensors only).
    3. Decide, in this order (``trigger`` is ``None`` for the policy):
       ``u > tau``           -> trigger ``"uncertainty"``, ``expert(p, ep.goal, ep.obstacles)``, ``"takeover"``
       ``reasons`` not empty -> trigger ``"guard"``; ``repair`` given and no ``"stale"`` ->
                                ``repair(p, samples[0], ep.perceived, margin)``, ``"repair"``; else takeover as above
       else                  -> ``samples[0]``, ``"policy"``
    4. Execute only the first ``n_exec`` steps: ``pts, event = execute(p, chunk[:n_exec], ep.obstacles)``; one label
       per executed step; extend ``trail``. Then ``ep.notify(cycle, who)``.
       ``prev = (samples[0], n_exec)`` after every cycle that is not a takeover; after a takeover keep ``prev``
       as it was (``hand_back`` decides whether to drop it).
    5. Stop with ``"collision"`` if ``event`` is not None, with ``"goal"`` if ``|p - ep.goal| < ep.GOAL_TOL``
       (true goal), else ``"timeout"`` after the last cycle.

    Returns a dict with exactly these keys:
        ``status`` (goal | collision | timeout), ``success``, ``collision`` (bool), ``n_chunks`` (cycles run),
        ``takeovers`` (expert cycles), ``trig_uncertainty``, ``trig_guard`` (counts), ``faults_run`` (cycles where
        the policy's own or repaired chunk ran while ``fault in FAULTS``), ``samples_drawn``, ``handbacks``,
        ``steps`` (= ``len(authority)``), ``authority`` (one str per executed step), ``segments``
        (``takeover_segments(authority, triggers)``, ``triggers`` = one trigger per executed step, ``None`` for
        policy and hold steps), ``log`` (one ``{"u", "fault", "who"}`` per cycle, ``u`` as float), ``path`` (``trail`` as a list of ``[x, y]``), ``min_clearance`` (smallest
        ``|point - center| - radius`` over every visited point and true obstacle).
    """
    # BEGIN TODO 6
    policy = world.toy_vla if policy is None else policy
    expert = world.expert_chunk if expert is None else expert
    belief = ep.observe_goal()
    previous = None
    trail = [ep.start]
    authority = []
    triggers = []
    cycle_triggers = []
    log = []
    handbacks = 0
    who = "policy"
    status = "timeout"
    sample_count = world.K_MAX if uncert == "ksample" else 1
    for cycle in range(ep.MAX_CHUNKS):
        if who == "takeover":
            belief, hold, reset = hand_back(ep, handback, belief)
            handbacks += 1
            if reset:
                previous = None
            if hold:
                points, event = world.execute(
                    trail[-1], np.zeros((hold, 2)), ep.obstacles
                )
                trail.extend(points[1:])
                steps = len(points) - 1
                authority.extend(["hold"] * steps)
                triggers.extend([None] * steps)
                if event is not None:
                    status = "collision"
                    break

        position = trail[-1]
        observed = trail[max(0, len(trail) - 1 - latency)]
        samples, age, fault = policy(
            ep, observed, sample_count, belief, latency
        )
        proposal = samples[0]
        case = dict(
            start=position, obstacles=ep.perceived, age_ms=age,
            action_chunk=proposal,
        )
        reasons = guard(case, margin)
        if reasons == ["contract"]:
            uncertainty, trigger = 0.0, "guard"
        else:
            uncertainty = _uncertainty(samples, uncert, previous)
            trigger = _trigger(uncertainty, tau, reasons)
        if trigger is None:
            chunk, who = proposal, "policy"
        elif (
            trigger == "guard" and repair is not None
            and "stale" not in reasons and "contract" not in reasons
        ):
            chunk = repair(position, proposal, ep.perceived, margin)
            who = "repair"
        else:
            chunk, who = expert(position, ep.goal, ep.obstacles), "takeover"

        points, event = world.execute(position, chunk[:n_exec], ep.obstacles)
        trail.extend(points[1:])
        steps = len(points) - 1
        authority.extend([who] * steps)
        triggers.extend([trigger] * steps)
        cycle_triggers.append(trigger)
        log.append(dict(u=uncertainty, fault=fault, who=who))
        ep.notify(cycle, who)
        if who != "takeover":
            previous = (proposal, n_exec)
        if event is not None:
            status = "collision"
            break
        if np.linalg.norm(trail[-1] - ep.goal) < ep.GOAL_TOL:
            status = "goal"
            break

    return dict(
        status=status,
        success=status == "goal",
        collision=status == "collision",
        n_chunks=len(log),
        takeovers=sum(row["who"] == "takeover" for row in log),
        trig_uncertainty=cycle_triggers.count("uncertainty"),
        trig_guard=cycle_triggers.count("guard"),
        faults_run=sum(
            row["who"] != "takeover" and row["fault"] in world.FAULTS
            for row in log
        ),
        samples_drawn=sample_count * len(log),
        handbacks=handbacks,
        steps=len(authority),
        authority=authority,
        segments=takeover_segments(authority, triggers),
        log=log,
        path=np.asarray(trail).tolist(),
        min_clearance=_min_clearance(trail, ep.obstacles),
    )
    # END TODO 6


def _uncertainty(
    samples: np.ndarray, mode: str, previous: tuple[np.ndarray, int] | None
) -> float:
    """Score the proposal using sample disagreement or temporal consistency."""
    if mode == "ksample":
        return chunk_uncertainty(samples)
    if previous is None:
        return 0.0
    prior_chunk, offset = previous
    return acc_uncertainty(prior_chunk, offset, samples[0])


def _trigger(
    uncertainty: float, tau: float, reasons: Sequence[str]
) -> str | None:
    """Return the trigger with precedence when both gates reject."""
    if uncertainty > tau:
        return "uncertainty"
    return "guard" if reasons else None


def _min_clearance(
    trail: Sequence[np.ndarray], obstacles: Sequence[Mapping[str, Any]]
) -> float:
    """Return the closest visited waypoint to any ground-truth disc."""
    path = np.asarray(trail)
    closest = float("inf")
    for obstacle in obstacles:
        distances = np.linalg.norm(path - obstacle["center"], axis=1)
        closest = min(closest, float(distances.min()) - obstacle["radius"])
    return closest


# ============================================================================ TODO 7 · single-sample uncertainty
def acc_uncertainty(
    prev_chunk: npt.ArrayLike, offset: int, chunk: npt.ArrayLike
) -> float:
    """Action-chunk consistency with ONE sample (VLA-FAIL's ACC idea, simplified).

    ``prev_chunk`` was proposed ``offset`` steps ago from the point where those steps started; its steps
    ``offset .. H-1`` and the first ``H - offset`` steps of ``chunk`` should describe the same motion from here.
    Turn both overlaps into waypoints relative to the current point (cumulative sums) and return the largest
    distance between matching waypoints. No overlap (``offset >= H``) gives ``0.0``. Identical motion gives 0.
    """
    # BEGIN TODO 7
    overlap = world.H - offset
    if overlap <= 0:
        return 0.0
    prior = np.asarray(prev_chunk, dtype=float)[offset:]
    current = np.asarray(chunk, dtype=float)[:overlap]
    differences = np.cumsum(current - prior, axis=0)
    return float(np.linalg.norm(differences, axis=1).max())
    # END TODO 7


# ============================================================================ TODO 8 · hand-back
def hand_back(
    ep: world.Episode, mode: str, belief: np.ndarray
) -> tuple[np.ndarray, int, bool]:
    """What happens when authority comes back to the policy after a takeover. Returns ``(belief, hold, reset)``.

    ``"resume"``  keep the old goal belief, no hold, keep ``prev`` -> ``(belief, 0, False)``
    ``"replan"``  re-perceive (``ep.observe_goal()``), hold ``HOLD_STEPS`` steps while the new observation arrives,
                  drop the old chunk -> ``(new_belief, HOLD_STEPS, True)``
    Anything else: ``ValueError``.
    """
    # BEGIN TODO 8
    if mode == "resume":
        return belief, 0, False
    if mode == "replan":
        return ep.observe_goal(), HOLD_STEPS, True
    raise ValueError(f"Unknown hand-back mode: {mode!r}")
    # END TODO 8


# ============================================================================ TODO 9 · authority segments
def takeover_segments(
    authority: Sequence[str], triggers: Sequence[str | None]
) -> list[dict[str, Any]]:
    """Every maximal run of steps whose label is ``"takeover"`` or ``"repair"`` (a run may mix the two).

    Returns ``[{"trigger": triggers[start], "start": start, "end": end}, ...]`` in order, ``end`` exclusive
    (step indices into ``authority``). ``"policy"`` and ``"hold"`` steps end a run.
    """
    # BEGIN TODO 9
    segments = []
    start = None
    for index, who in enumerate(authority):
        if who in ("takeover", "repair"):
            if start is None:
                start = index
        elif start is not None:
            segments.append(
                dict(trigger=triggers[start], start=start, end=index)
            )
            start = None
    if start is not None:
        segments.append(
            dict(trigger=triggers[start], start=start, end=len(authority))
        )
    return segments
    # END TODO 9


# ============================================================================ TODO 10 · jerk at switches
def switch_jerk(
    path: npt.ArrayLike,
    authority: Sequence[str],
    n_exec: int = world.H,
    w: int = 3,
) -> dict[str, float | int | None]:
    """Jerk (third difference of position) around authority switches and around ordinary chunk boundaries.

    ``path`` has ``len(authority) + 1`` points; step ``i`` moves ``path[i] -> path[i+1]``.
    ``j[t] = |path[t+3] - 3 path[t+2] + 3 path[t+1] - path[t]|`` for every valid ``t``.
    A *switch* is a step ``i >= 1`` with ``authority[i] != authority[i-1]``. A *boundary* is a step ``i >= 1`` with
    ``i % n_exec == 0`` that is not a switch. For each event take ``max j[t]`` over ``i - w <= t <= i + w``
    (valid ``t`` only; skip the event if none). Returns ``{"switch", "boundary"}`` (mean of those maxima, ``None``
    if no event) and ``{"n_switch", "n_boundary"}`` (events used).
    """
    # BEGIN TODO 10
    positions = np.asarray(path, dtype=float)
    jerk = np.linalg.norm(np.diff(positions, n=3, axis=0), axis=1)
    switches = []
    boundaries = []
    for index in range(1, len(authority)):
        if authority[index] != authority[index - 1]:
            group = switches
        elif index % n_exec == 0:
            group = boundaries
        else:
            continue
        window = jerk[max(0, index - w):index + w + 1]
        if window.size:
            group.append(float(window.max()))
    return dict(
        switch=float(np.mean(switches)) if switches else None,
        boundary=float(np.mean(boundaries)) if boundaries else None,
        n_switch=len(switches),
        n_boundary=len(boundaries),
    )
    # END TODO 10


# ============================================================================ Bonus · repair
def repair_chunk(
    start: npt.ArrayLike,
    chunk: npt.ArrayLike,
    obstacles: Sequence[Mapping[str, Any]],
    margin: float = world.MARGIN,
) -> np.ndarray:
    """Keep the longest prefix of steps that is safe on its own, replace every later step by ``[0, 0]``.

    A step is safe if its length is ``<= VMAX``, its end point is inside ``[LO, HI]^2`` and its segment stays farther
    than ``radius + margin`` from every obstacle. The result always has shape ``(H, 2)`` and passes
    ``guard`` (given a fresh observation) whenever the start point itself is inside the workspace and farther than
    ``radius + margin`` from every obstacle.
    """
    # BEGIN BONUS
    repaired = np.zeros((world.H, 2))
    if not check_contract(chunk):
        return repaired

    position = np.asarray(start, dtype=float)
    steps = np.asarray(chunk, dtype=float)
    for index, step in enumerate(steps):
        endpoint = position + step
        if np.linalg.norm(step) > world.VMAX:
            break
        if np.any(endpoint < world.LO) or np.any(endpoint > world.HI):
            break
        if swept_collision(position, steps[index:index + 1], obstacles, margin):
            break
        repaired[index] = step
        position = endpoint
    return repaired
    # END BONUS


# ============================================================================ Bonus · blend
def blend_switch(
    prev_step: npt.ArrayLike, chunk: npt.ArrayLike, n: int = 3
) -> np.ndarray:
    """Soften a switch: step ``i < n`` becomes ``(1 - a) * prev_step + a * chunk[i]`` with ``a = (i + 1) / (n + 1)``;
    later steps are unchanged. ``prev_step`` is the last executed step ``(2,)``. Returns a new ``(H, 2)`` array.
    The blended chunk must still go through ``guard`` before it runs.
    """
    # BEGIN BONUS
    blended = np.array(chunk, dtype=float, copy=True)
    previous = np.asarray(prev_step, dtype=float)
    for index in range(min(n, len(blended))):
        weight = (index + 1) / (n + 1)
        blended[index] = (1 - weight) * previous + weight * blended[index]
    return blended
    # END BONUS
