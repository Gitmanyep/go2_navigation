"""Headless TAMAGO-03. Emit only fresh, gated measurements on a private socket."""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import socket
import time

import numpy as np

from .alsa import capture, library
from .bird_localizer import YamnetBirdDetector, YAMNET_SAMPLES
from .music import (FS, N_CHANNELS, AdaptiveNoiseGate, BroadbandGevdMusic,
                    SpatialNoiseTracker, SpatialSpectrumSmoother, load_geometry)

ROOT = Path(__file__).resolve().parents[1]
MODELS = ROOT / 'acoustic/models'


class Listener:
    def __init__(self):
        cfg = json.loads((ROOT/'config/acoustic.json').read_text())
        self.cfg = cfg
        self.hop = round(FS*cfg['output_interval_s'])
        self.interval = round(FS*cfg['detection_interval_s'])
        self.window = round(FS*cfg['doa_window_s'])
        self.calibration = round(FS*cfg['noise_calibration_s'])
        if not (0 < self.hop <= self.interval <= FS//4 and self.interval % self.hop == 0
                and 512 <= self.window <= FS//4 and self.calibration >= YAMNET_SAMPLES
                and 0 < cfg['bird_threshold'] <= 1):
            raise ValueError('Invalid TAMAGO timing or detection configuration')
        self.detector = YamnetBirdDetector(str(MODELS/'yamnet.tflite'),
                                           str(MODELS/'yamnet_class_map.csv'), cfg['bird_threshold'])
        if (tuple(self.detector.input_info['shape']) not in ((YAMNET_SAMPLES,), (1,YAMNET_SAMPLES))
                or np.prod(self.detector.output_info['shape']) != len(self.detector.class_names)):
            raise ValueError('Unexpected YAMNet tensors')
        self.music = BroadbandGevdMusic(load_geometry(ROOT/'config/microphones.xml'),
                                       freq_low=cfg['freq_low_hz'], freq_high=cfg['freq_high_hz'],
                                       eig_threshold=cfg['eig_threshold'])
        self.noise = SpatialNoiseTracker(N_CHANNELS, diag_load=cfg['spatial_diag_load'])
        self.gate = AdaptiveNoiseGate(N_CHANNELS)
        self.spectrum = SpatialSpectrumSmoother(cfg['spectrum_alpha'])
        self.ring = deque(maxlen=math.ceil(YAMNET_SAMPLES/self.hop))
        self.samples = 0
        self.next_detection = YAMNET_SAMPLES
        self.event = None

    def reject(self, reason):
        self.spectrum.reset()
        return dict(valid=False, reason=reason)

    def observe(self, block, end):
        self.ring.append(block)
        self.samples += len(block)
        if len(self.ring) < self.ring.maxlen:
            return self.reject('calibrating')
        audio = np.concatenate(self.ring)[-YAMNET_SAMPLES:]
        cfg = self.cfg
        if self.samples >= self.next_detection:
            self.next_detection = self.samples + self.interval
            if self.samples <= self.calibration:
                self.gate.update(audio)
                self.noise.update(audio, is_calibration=True)
                return self.reject('calibrating')
            # No bird-hold or vote from a previous positive classification.
            channel = int(np.argmax(np.mean(audio**2, axis=0)))
            self.event = self.detector.process(self.gate.process(audio[:, channel], channel))
            self.classified_end = end
        if self.samples <= self.calibration:
            return self.reject('calibrating')
        if self.event is None:
            return self.reject('no_bird')
        window = audio[-self.window:]
        if np.any(np.ptp(window, axis=0) == 0) or len({ch.tobytes() for ch in window.T}) != N_CHANNELS:
            return self.reject('missing_or_duplicate_channel')
        score, level, bins = self.music.score(window, self.noise.rn_inv_sqrt)
        raw, ratio, margin, _ = self.music.estimate_score(score)
        if not (bins >= cfg['min_active_bins'] and level >= max(cfg['level_threshold_db'],
                self.noise.baseline_level_db + cfg['level_margin_db'])
                and ratio >= cfg['raw_confidence_threshold'] and margin >= cfg['raw_margin_threshold']):
            return self.reject('unreliable_frame')
        angle, ratio, margin, _ = self.music.estimate_score(self.spectrum.update(score))
        if not (ratio >= cfg['confidence_threshold'] and margin >= cfg['margin_threshold']):
            return self.reject('ambiguous_peak')
        if abs((angle-raw+180) % 360 - 180) >= 10:
            return self.reject('peak_changed')
        _, name, bird_score = self.event
        return dict(valid=True, reason='bird', event=name, bird_score=bird_score,
                    classified_end_mono=self.classified_end,
                    mic_deg=angle, peak_ratio=ratio, margin=margin)


def measurements(device, rate, listener):
    """Keep the private link alive across PCM loss. Only retry ALSA reads."""
    while True:
        stream = capture(device, rate, listener.hop)
        try:
            while True:
                try:
                    end, block = next(stream)
                except (OSError, StopIteration) as exc:
                    print('ALSA disconnected:', repr(exc), flush=True)
                    yield time.monotonic(), dict(valid=False, reason='mic_disconnected')
                    break
                stamp = end - listener.window/(2*FS)
                yield stamp, listener.observe(block, end)
        finally:
            stream.close()
        time.sleep(1.)
        # Rebuild every audio window, classifier state and noise calibration.
        listener = Listener()


def main():
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument('--check', action='store_true', help='Load dependencies and assets without opening audio')
    parser.add_argument('--fd', type=int)
    parser.add_argument('--device')
    parser.add_argument('--rate', type=int, choices=(16000, 48000), default=16000)
    parser.add_argument('--yaw-deg', type=float)
    args = parser.parse_args()
    library()
    listener = Listener()
    print('TAMAGO', listener.detector.input_info['shape'], 'labels', len(listener.detector.class_names),
          'array', listener.music.pos.shape, 'config', listener.cfg, flush=True)
    if args.check:
        return
    if args.fd is None or not args.device or args.yaw_deg is None or not -180 <= args.yaw_deg <= 180:
        parser.error('Use bin/go2-acoustic with --device and --yaw-deg')
    with socket.socket(fileno=args.fd) as link:
        link.settimeout(.1)
        for seq, (stamp, row) in enumerate(measurements(args.device, args.rate, listener)):
            if row['valid']:
                row['azimuth_deg'] = (row['mic_deg'] + args.yaw_deg + 180) % 360 - 180
            row.update(seq=seq, capture_mono=stamp, age_ms=round(1000*(time.monotonic()-stamp), 2))
            data = json.dumps(row, allow_nan=False)
            link.sendall(data.encode())
            print(data, flush=True)


if __name__ == '__main__':
    main()
