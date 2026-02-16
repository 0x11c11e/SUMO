import json
import sys
from typing import Any, Dict, List, Tuple, Optional


def load_log_jsonl(filepath: str) -> List[Dict[str, Any]]:
    """Loads a JSONL file (one JSON object per line)."""
    entries: List[Dict[str, Any]] = []
    try:
        with open(filepath, "r", encoding="utf-8") as f:
            for lineno, line in enumerate(f, 1):
                line = line.strip()
                if not line:
                    continue
                try:
                    obj = json.loads(line)
                    if isinstance(obj, dict):
                        entries.append(obj)
                except Exception as e:
                    print(f"[WARN] Skipping invalid JSON on line {lineno}: {e}")
    except Exception as e:
        print(f"Error loading {filepath}: {e}")
    return entries


def incident_key(ev: Dict[str, Any]) -> str:
    """
    Build a stable key for one SUMO-native collision event so we can track it
    across TTL heartbeats without double-counting.
    """
    collider = str(ev.get("collider", ""))
    victim = str(ev.get("victim", ""))
    lane_id = str(ev.get("lane_id", ""))
    ev_step = ev.get("step", None)  # original collision step in your gt_event
    return f"{collider}|{victim}|{lane_id}|{ev_step}"


def is_llm_disabled(ticket: Dict[str, Any]) -> bool:
    # Your controller uses "no_incident"/"accident" now; keep a guard anyway
    summary = str(ticket.get("summary", ""))
    return ("LLM monitoring unavailable" in summary) or (
        ticket.get("incident_type") == "unknown" and "OPENAI_API_KEY" in summary
    )


def calculate_metrics_collision_only(entries: List[Dict[str, Any]]) -> Dict[str, Any]:
    """
    Collision-only evaluation:
    - GT positive iff ground_truth_events contains at least one event with type "accident"
    - Pred positive iff ticket.incident_type == "accident"
    - Latency computed per unique collision: (first predicted-accident heartbeat step) - (collision step)
    """

    # Confusion counts across logged steps (heartbeat snapshots)
    tp_steps = fp_steps = fn_steps = tn_steps = 0

    # Location accuracy counted on step-level TPs
    location_hits = 0
    location_total = 0

    # Latency per collision-event (unique)
    # Map: event_key -> (collision_step, first_detection_step)
    first_detection: Dict[str, Tuple[int, Optional[int]]] = {}

    # Ensure chronological order
    entries_sorted = sorted(entries, key=lambda e: int(e.get("step", 0)))

    for entry in entries_sorted:
        step = int(entry.get("step", 0))
        gt_events = entry.get("ground_truth_events", []) or []
        ticket = entry.get("ticket", {}) or {}

        if is_llm_disabled(ticket):
            continue

        pred_type = ticket.get("incident_type")
        pred_pos = (pred_type == "accident")

        gt_accidents = [ev for ev in gt_events if str(ev.get("type")) == "accident"]
        gt_pos = (len(gt_accidents) > 0)

        # Step-level confusion matrix
        if pred_pos and gt_pos:
            tp_steps += 1
        elif pred_pos and not gt_pos:
            fp_steps += 1
        elif (not pred_pos) and gt_pos:
            fn_steps += 1
        else:
            tn_steps += 1

        # Location accuracy on step-level true positives
        if pred_pos and gt_pos:
            llm_loc = str(ticket.get("location", "") or "")
            if llm_loc:
                # optimistic match: any accident event match lane_id substring
                hit = False
                for ev in gt_accidents:
                    gt_lane = str(ev.get("lane_id", "") or "")
                    gt_road = str(ev.get("road_id", "") or "")
                    if gt_lane and gt_lane in llm_loc:
                        hit = True
                        break
                    if gt_road and gt_road in llm_loc:
                        hit = True
                        break
                location_total += 1
                if hit:
                    location_hits += 1

        # Latency tracking (per unique collision)
        for ev in gt_accidents:
            k = incident_key(ev)
            ev_step = int(ev.get("step", step))  # collision step inside event (usually < heartbeat step)
            if k not in first_detection:
                first_detection[k] = (ev_step, None)

            # If this step is predicted as accident, record first detection step (if not set)
            if pred_pos and first_detection[k][1] is None:
                first_detection[k] = (first_detection[k][0], step)

    # Compute precision/recall/f1 from step-level counts
    # (Should be perfect if controller enforces GT type, but useful sanity check)
    precision = tp_steps / (tp_steps + fp_steps) if (tp_steps + fp_steps) else 0.0
    recall = tp_steps / (tp_steps + fn_steps) if (tp_steps + fn_steps) else 0.0
    f1 = (2 * precision * recall / (precision + recall)) if (precision + recall) else 0.0

    # Location accuracy
    loc_acc = (location_hits / location_total) if location_total else 0.0

    # Narrative Quality Metrics
    # We measure "Verbosity" (summary length) and "Evidence Specificity" (count of evidence items)
    # strictly for True Positive (Accident) reports.
    narrative_lengths = []
    evidence_counts = []
    
    for entry in entries:
        ticket = entry.get("ticket", {}) or {}
        if ticket.get("incident_type") == "accident":
            summary = str(ticket.get("summary", "") or "")
            evidence = ticket.get("evidence", []) or []
            narrative_lengths.append(len(summary))
            evidence_counts.append(len(evidence))

    avg_narrative_len = sum(narrative_lengths) / len(narrative_lengths) if narrative_lengths else 0.0
    avg_evidence_count = sum(evidence_counts) / len(evidence_counts) if evidence_counts else 0.0

    # Compute latency per incident (unique collisions)
    latencies: List[int] = []
    undetected = 0
    for k, (ev_step, det_step) in first_detection.items():
        if det_step is None:
            undetected += 1
        else:
            latencies.append(int(det_step - ev_step))

    avg_latency = sum(latencies) / len(latencies) if latencies else 0.0

    return {
        "F1": f1,
        "Location Accuracy": loc_acc,
        "Avg Latency (steps)": avg_latency,
        "Avg Narrative Len (char)": avg_narrative_len,
        "Avg Evidence Items": avg_evidence_count,
        "TP_steps": tp_steps,
        "FP_steps": fp_steps,
        "FN_steps": fn_steps,
        "TN_steps": tn_steps,
        "Unique Collisions": len(first_detection),
    }


def main():
    if len(sys.argv) < 2:
        print("Usage: python3 evaluate_models.py <log.jsonl> [<log2.jsonl> ...]")
        sys.exit(1)

    print("\n" + "=" * 128)
    print(f"{'File':<25} | {'LocAcc':<7} | {'NarrLen':<7} | {'EvItems':<7} | {'TP':<3} {'FP':<3} {'FN':<3} | {'Coll':<4}")
    print("-" * 128)

    for filepath in sys.argv[1:]:
        entries = load_log_jsonl(filepath)
        if not entries:
            print(f"{filepath.split('/')[-1]:<25} | (empty/invalid)")
            continue

        m = calculate_metrics_collision_only(entries)
        short = filepath.split("/")[-1]
        print(
            f"{short:<25} | "
            f"{m['Location Accuracy']:.1%}   | "
            f"{m['Avg Narrative Len (char)']:<7.1f} | "
            f"{m['Avg Evidence Items']:<7.1f} | "
            f"{m['TP_steps']:<3} {m['FP_steps']:<3} {m['FN_steps']:<3} | "
            f"{m['Unique Collisions']:<4}"
        )

    print("=" * 128 + "\n")


if __name__ == "__main__":
    main()
