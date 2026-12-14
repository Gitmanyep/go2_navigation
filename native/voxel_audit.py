"""Summarize voxel transport evidence; offline checks are not live acceptance."""
import argparse
import json
from pathlib import Path
import statistics


def summarize(run):
    run = Path(run)
    def rows(name):
        p = run/name
        if not p.exists():
            return []
        result = []
        for line in p.read_text().splitlines():
            try:
                result.append(json.loads(line))
            except json.JSONDecodeError:
                continue  # SIGTERM can leave the final JSONL write incomplete.
        return result
    samples = rows('voxel_samples.jsonl')
    statuses = rows('status.jsonl')
    report = dict(accepted_voxel_frames=len(samples), live_transport_samples_available=bool(samples),
                  frame_ids=sorted({s['frame'] for s in samples}),
                  motion_commands_sent=0, timestamp_alignment_verified=False,
                  traversability_suitable_for_control=False,
                  note='Voxel count is occupied map cells, not single-scan LiDAR returns.')
    if samples:
        points = [s['points'] for s in samples]
        times = [s['receive_monotonic_s'] for s in samples]
        report.update(median_voxels=statistics.median(points), min_voxels=min(points), max_voxels=max(points),
                      receive_hz=(len(times)-1)/(times[-1]-times[0]) if len(times)>1 and times[-1]>times[0] else None,
                      max_processing_ms=max(s['processing_ms'] for s in samples),
                      resolutions_m=sorted({s['resolution_m'] for s in samples}),
                      source_stamp_nonincreasing=sum(b['source_stamp']<=a['source_stamp'] for a,b in zip(samples,samples[1:])))
    if statuses:
        last = statuses[-1]
        report.update(bridge_counts=last.get('counts',{}), bridge_errors=last.get('errors',{}),
                      last_voxel_display=last.get('voxel_display'),
                      last_lidar_state=last.get('details',{}).get('lidar_state'))
    return report


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('run',type=Path)
    print(json.dumps(summarize(p.parse_args().run),indent=2))
