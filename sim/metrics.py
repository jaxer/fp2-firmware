"""Truth matching and streaming quality metrics; no firmware decisions duplicated."""

import numpy as np


class Scorer:
    def __init__(self, dt=0.1, radius=0.6, *, position_error=False):
        self.dt, self.radius = dt, radius
        self.frames = self.opportunities = self.track_opportunities = self.detected = (
            self.false
        ) = self.total = 0
        self.track_hits = self.switches = self.count_error = self.zone_correct = 0
        self.errors = []
        self.position_errors = [] if position_error else None
        self.last_ids = {}
        self.entry_latencies, self.leave_latencies = [], []
        self.pending_entry = self.pending_leave = None
        self.was_truth = False
        self.hold = self.max_hold = 0
        self.unresolved_entries = self.unresolved_leaves = 0

    def add(
        self, t, truth, points, tracks, zones, *, point_truth=None, truth_zones=None
    ):
        self.frames += 1
        centers = np.array(
            list((truth if point_truth is None else point_truth).values())
        ).reshape(-1, 3)
        self.track_opportunities += len(truth)
        self.opportunities += len(centers)
        xyz = np.column_stack(
            (
                points[:, 0] * np.cos(points[:, 2]) * np.sin(points[:, 1]),
                points[:, 0] * np.cos(points[:, 2]) * np.cos(points[:, 1]),
                points[:, 0] * np.sin(points[:, 2]),
            )
        )
        d = np.linalg.norm(xyz[:, None, :] - centers[None, :, :], axis=2)
        self.total += len(points)
        self.false += (
            int(np.sum(np.min(d, axis=1) > self.radius))
            if len(centers)
            else len(points)
        )
        for j, p in enumerate(centers):
            hits = np.where(d[:, j] <= self.radius)[0]
            if len(hits):
                self.detected += 1
                # Highest-SNR matched point, not the closest reference-selected point.
                selected = hits[np.argmax(points[hits, 4])]
                hit = points[selected]
                r = np.linalg.norm(p)
                az, el = np.arctan2(p[0], p[1]), np.arcsin(p[2] / r)
                self.errors.append(
                    [abs(hit[0] - r), abs(hit[1] - az), abs(hit[2] - el)]
                )
                if self.position_errors is not None:
                    self.position_errors.append(float(d[selected, j]))
        # Greedy unique nearest-neighbour matching; explicit .6 m gate.
        pairs = sorted(
            (np.linalg.norm(track[:2] - p[:2]), i, identity)
            for i, track in enumerate(tracks)
            for identity, p in truth.items()
        )
        used_t, used_g = set(), set()
        for distance, i, identity in pairs:
            if distance > self.radius or i in used_t or identity in used_g:
                continue
            used_t.add(i)
            used_g.add(identity)
            self.track_hits += 1
            tid = int(tracks[i, 4])
            if identity in self.last_ids and self.last_ids[identity] != tid:
                self.switches += 1
            self.last_ids[identity] = tid
        self.count_error += abs(len(tracks) - len(truth))
        if truth_zones is None:
            truth_zones = (
                int(any(p[0] > 0 for p in centers))
                | int(any(p[0] <= 0 for p in centers)) << 1
            )
        self.zone_correct += zones == truth_zones
        present, expected = bool(len(tracks)), bool(truth)
        if expected and not self.was_truth:
            self.pending_entry = t
        if not expected and self.was_truth:
            if self.pending_entry is not None:
                self.unresolved_entries += 1
                self.pending_entry = None
            self.pending_leave = t
        if expected and present and self.pending_entry is not None:
            self.entry_latencies.append(t - self.pending_entry)
            self.pending_entry = None
        if not expected and not present and self.pending_leave is not None:
            self.leave_latencies.append(t - self.pending_leave)
            self.pending_leave = None
        self.hold = self.hold + self.dt if expected and present else 0
        self.max_hold = max(self.max_hold, self.hold)
        self.was_truth = expected

    def result(self):
        e = np.mean(self.errors, axis=0) if self.errors else [None] * 3
        mean = lambda values: float(np.mean(values)) if values else None
        result = dict(
            frames=self.frames,
            detection_probability=self.detected / self.opportunities
            if self.opportunities
            else None,
            false_points_per_frame=self.false / self.frames,
            ghost_rate=self.false / self.total if self.total else 0.0,
            range_mae_m=e[0],
            azimuth_mae_rad=e[1],
            elevation_mae_rad=e[2],
            track_continuity=self.track_hits / self.track_opportunities
            if self.track_opportunities
            else None,
            id_switches=self.switches,
            people_count_mae=self.count_error / self.frames,
            entry_latency_s=mean(self.entry_latencies),
            leave_latency_s=mean(self.leave_latencies),
            unresolved_entries=self.unresolved_entries
            + (self.pending_entry is not None),
            unresolved_leaves=int(self.pending_leave is not None),
            presence_hold_s=self.max_hold,
            zone_accuracy=self.zone_correct / self.frames,
        )
        if self.position_errors is not None:
            result["position_mae_m"] = mean(self.position_errors)
        return result
