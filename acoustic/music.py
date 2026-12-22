"""TAMAGO_Bird_Radar GEVD-MUSIC, noise calibration and spectral gate.
Adapted from src/listenv3.py and src/tamago_live_doa.py for the headless listener.
"""
from __future__ import annotations

import xml.etree.ElementTree as ET
import numpy as np

FS = 16_000
N_CHANNELS = 8
SPEED_OF_SOUND = 343.0
EPS = 1e-12


def load_geometry(path: str) -> np.ndarray:
    root = ET.parse(path).getroot()
    entries = []
    for position in root.findall(".//position"):
        entries.append((
            int(position.attrib["id"]),
            float(position.attrib["x"]),
            float(position.attrib["y"]),
            float(position.attrib.get("z", 0.0)),
        ))
    entries.sort(key=lambda item: item[0])
    expected = list(range(N_CHANNELS))
    if [item[0] for item in entries] != expected:
        raise ValueError(f"geometry must contain microphone ids {expected}")
    if not np.isfinite(np.asarray(entries, dtype=float)).all():
        raise ValueError("microphone coordinates must be finite")
    if any(abs(item[3]) > 1e-6 for item in entries):
        raise ValueError("horizontal array required")
    return np.array([[item[1], item[2]] for item in entries], dtype=np.float64)


class SpatialNoiseTracker:
    """Online 8x8 spatial noise covariance Rn(f) tracker for GEVD-MUSIC."""

    def __init__(self, channels: int, n_fft: int = 512, hop: int = 128,
                 alpha: float = 0.95, diag_load: float = 2e-2):
        self.channels = int(channels)
        self.n_fft = int(n_fft)
        self.hop = int(hop)
        self.alpha = float(alpha)
        self.diag_load = float(diag_load)
        self.window = np.hanning(self.n_fft).astype(np.float64)
        self.rn = None
        self.rn_inv_sqrt = None
        self.baseline_level_db = None
        self._eye = np.eye(self.channels, dtype=np.complex128)[None, :, :]

    def update(self, multichannel: np.ndarray, is_calibration: bool = False) -> None:
        data = np.asarray(multichannel, dtype=np.float64)
        if len(data) < self.n_fft:
            return

        rms = float(np.sqrt(np.mean(data ** 2))) + EPS
        level_db = 20.0 * np.log10(rms)
        if is_calibration:
            if self.baseline_level_db is None:
                self.baseline_level_db = level_db
            else:
                self.baseline_level_db = 0.8 * self.baseline_level_db + 0.2 * level_db
        elif self.baseline_level_db is not None and level_db > self.baseline_level_db + 3.0:
            # Skip update if audio is >3 dB louder than calibrated noise floor
            # to avoid absorbing weak distant bird calls into Rn(f).
            return

        starts = range(0, len(data) - self.n_fft + 1, self.hop)
        frames = np.stack(
            [data[s:s + self.n_fft] * self.window[:, None] for s in starts],
            axis=0,
        )
        X = np.fft.rfft(frames, n=self.n_fft, axis=1)  # (T, F, M)
        rn_est = np.einsum("tfc,tfd->fcd", X, np.conj(X)) / max(len(frames), 1)

        if self.rn is None:
            self.rn = rn_est
        else:
            self.rn = self.alpha * self.rn + (1.0 - self.alpha) * rn_est

        trace_mean = np.real(np.trace(self.rn, axis1=1, axis2=2)) / self.channels
        rn_loaded = self.rn + (self.diag_load * trace_mean + EPS)[:, None, None] * self._eye

        eigvals, eigvecs = np.linalg.eigh(rn_loaded)
        eigvals = np.maximum(eigvals, 1e-12)
        self.rn_inv_sqrt = np.einsum(
            "fij,fj,fkj->fik", eigvecs, 1.0 / np.sqrt(eigvals), np.conj(eigvecs)
        )


class BroadbandGevdMusic:
    """Broadband GEVD-MUSIC localizer with eigenvalue SNR bin gating."""

    def __init__(self, geometry: np.ndarray, fs: int = FS,
                 freq_low: float = 1500.0, freq_high: float = 7000.0,
                 n_fft: int = 512, hop: int = 128, step_deg: float = 1.0,
                 n_sources: int = 1, eig_threshold: float = 1.8):
        self.pos = np.asarray(geometry, dtype=np.float64)[:, :2]  # (M, 2)
        self.n_ch = self.pos.shape[0]
        self.fs = int(fs)
        self.n_fft = int(n_fft)
        self.hop = int(hop)
        self.n_sources = int(n_sources)
        self.eig_threshold = float(eig_threshold)
        self.window = np.hanning(self.n_fft).astype(np.float64)

        self.azimuths = np.arange(-180.0, 180.0, float(step_deg), dtype=np.float64)
        rad = np.deg2rad(self.azimuths)
        u = np.stack([np.cos(rad), np.sin(rad)], axis=1)  # (A, 2)
        delays = (self.pos @ u.T) / SPEED_OF_SOUND        # (M, A)

        freqs = np.fft.rfftfreq(self.n_fft, 1.0 / self.fs)
        self.band_mask = (freqs >= freq_low) & (freqs <= freq_high)
        self.band_freqs = freqs[self.band_mask]           # (F,)

        # Far-field steering vectors: (F, M, A)
        self.steering = np.exp(
            1j * 2.0 * np.pi * self.band_freqs[:, None, None] * delays[None, :, :]
        )
        self._eye_band = np.eye(self.n_ch, dtype=np.complex128)[None, :, :]
        self._normalized = None
        self._whitener = None

    def score(self, doa_audio: np.ndarray,
              rn_inv_sqrt: np.ndarray | None = None
              ) -> tuple[np.ndarray, float, int]:
        data = np.asarray(doa_audio, dtype=np.float64)
        rms = float(np.sqrt(np.mean(data ** 2))) + EPS
        level_db = 20.0 * np.log10(rms)

        if len(data) < self.n_fft:
            return np.ones(len(self.azimuths), dtype=np.float64), level_db, 0

        starts = range(0, len(data) - self.n_fft + 1, self.hop)
        frames = np.stack(
            [data[s:s + self.n_fft] * self.window[:, None] for s in starts],
            axis=0,
        )
        X = np.fft.rfft(frames, n=self.n_fft, axis=1)[:, self.band_mask, :]  # (T, F, M)
        Rx = np.einsum("tfc,tfd->fcd", X, np.conj(X)) / max(len(frames), 1)

        # Mild diagonal loading on Rx for numerical robustness
        tr = np.real(np.trace(Rx, axis1=1, axis2=2)) / self.n_ch
        Rx = Rx + (1e-3 * tr + EPS)[:, None, None] * self._eye_band

        if rn_inv_sqrt is not None:
            W = rn_inv_sqrt[self.band_mask]  # (F, M, M)
            Rx_w = W @ Rx @ W
        else:
            W = None
            Rx_w = Rx

        eigvals, eigvecs = np.linalg.eigh(Rx_w)  # ascending eigenvalues
        lambda_max = np.real(eigvals[:, -1])

        # Select frequency bins with strong signal-to-noise ratio (lambda_max >= threshold)
        active = lambda_max >= self.eig_threshold
        active_count = int(np.sum(active))
        if active_count == 0:
            # Do not manufacture a direction from noise-only bins.
            return np.ones(len(self.azimuths), dtype=np.float64), level_db, 0

        Us = eigvecs[active, :, -self.n_sources:]  # (F_act, M, K)
        # Calibration replaces the whitener on each update, then freezes it.
        # Reuse the normalized steering grid across overlapping DOA windows.
        if self._normalized is None or self._whitener is not rn_inv_sqrt:
            grid = self.steering if W is None else W @ self.steering
            self._normalized = grid / (np.linalg.norm(grid, axis=1, keepdims=True) + EPS)
            self._whitener = rn_inv_sqrt
        A_hat = self._normalized[active]

        # MUSIC pseudo-spectrum: 1 / (1 - ||Us^H * a_hat||^2)
        proj = np.einsum("fmk,fma->fka", np.conj(Us), A_hat)
        sig_power = np.sum(np.abs(proj) ** 2, axis=1)  # (F_act, A)
        p_music = 1.0 / np.maximum(1.0 - sig_power, 2e-2)

        # Weight each active bin by excess SNR (lambda_max - 1)
        weights = np.maximum(lambda_max[active] - 1.0, 0.1)[:, None]
        spectrum = np.sum(weights * p_music, axis=0) / np.sum(weights)
        return spectrum, level_db, active_count

    def estimate_score(self, score: np.ndarray) -> tuple[float, float, float, float]:
        score = np.asarray(score, dtype=np.float64)
        peak_idx = int(np.argmax(score))
        peak_val = float(score[peak_idx])
        angle = float(self.azimuths[peak_idx])

        median_val = float(np.median(score)) + EPS
        confidence = peak_val / median_val

        # Find runner-up peak at least 30 degrees away
        dist = np.abs((self.azimuths - angle + 180.) % 360. - 180.)
        far_mask = dist >= 30.0
        if np.any(far_mask):
            far_scores = np.where(far_mask, score, -np.inf)
            runner_idx = int(np.argmax(far_scores))
            runner_val = float(score[runner_idx])
            runner_angle = float(self.azimuths[runner_idx])
            margin = (peak_val - runner_val) / (peak_val + EPS)
        else:
            runner_angle = float("nan")
            margin = 1.0

        return angle, confidence, margin, runner_angle


class SpatialSpectrumSmoother:
    """Temporal EMA smoother for 360-degree spatial spectrum."""

    def __init__(self, alpha: float = 0.65):
        self.alpha = float(alpha)
        self.spectrum = None

    def reset(self) -> None:
        self.spectrum = None

    def update(self, score: np.ndarray) -> np.ndarray:
        score = np.asarray(score, dtype=np.float64)
        if self.spectrum is None or self.alpha <= 0:
            self.spectrum = score.copy()
        else:
            self.spectrum = self.alpha * self.spectrum + (1.0 - self.alpha) * score
        return self.spectrum


class AdaptiveNoiseGate:
    """Per-channel noise PSD estimate and conservative mono spectral gate."""

    def __init__(self, channels: int, frame_size: int = 512, hop: int = 256,
                 noise_alpha: float = 0.98, oversubtraction: float = 1.5,
                 min_gain: float = 0.15):
        self.channels = int(channels)
        self.frame_size = int(frame_size)
        self.hop = int(hop)
        self.noise_alpha = float(noise_alpha)
        self.oversubtraction = float(oversubtraction)
        self.min_gain = float(min_gain)
        self.window = np.sqrt(np.hanning(self.frame_size)).astype(np.float64)
        self.noise_psd = None

    def _frames(self, samples: np.ndarray) -> tuple[np.ndarray, int]:
        samples = np.asarray(samples, np.float64)
        pad = self.frame_size // 2
        padded = np.pad(samples, (pad, pad))
        remainder = (len(padded) - self.frame_size) % self.hop
        if remainder:
            padded = np.pad(padded, (0, self.hop - remainder))
        starts = range(0, len(padded) - self.frame_size + 1, self.hop)
        frames = np.stack([padded[start:start + self.frame_size] for start in starts])
        return frames, pad

    def update(self, multichannel: np.ndarray) -> None:
        multichannel = np.asarray(multichannel, np.float64)
        estimates = []
        for channel in range(self.channels):
            frames, _ = self._frames(multichannel[:, channel])
            spectrum = np.fft.rfft(frames * self.window[None, :], axis=1)
            estimates.append(np.median(np.abs(spectrum) ** 2, axis=0))
        estimate = np.stack(estimates, axis=0)
        if self.noise_psd is None:
            self.noise_psd = estimate
        else:
            self.noise_psd = (
                self.noise_alpha * self.noise_psd
                + (1.0 - self.noise_alpha) * estimate
            )

    def process(self, mono: np.ndarray, channel: int) -> np.ndarray:
        mono = np.asarray(mono, np.float64)
        if self.noise_psd is None:
            return mono.astype(np.float32)
        frames, pad = self._frames(mono)
        spectrum = np.fft.rfft(frames * self.window[None, :], axis=1)
        power = np.abs(spectrum) ** 2
        noise = self.noise_psd[int(channel)][None, :]
        gain = 1.0 - self.oversubtraction * noise / (power + EPS)
        gain = np.clip(gain, self.min_gain, 1.0)
        if gain.shape[1] >= 3:
            smooth = gain.copy()
            smooth[:, 1:-1] = (
                0.25 * gain[:, :-2]
                + 0.50 * gain[:, 1:-1]
                + 0.25 * gain[:, 2:]
            )
            gain = smooth
        reconstructed = np.fft.irfft(spectrum * gain, n=self.frame_size, axis=1)

        output_len = (len(frames) - 1) * self.hop + self.frame_size
        output = np.zeros(output_len, np.float64)
        norm = np.zeros(output_len, np.float64)
        for index, frame in enumerate(reconstructed):
            start = index * self.hop
            output[start:start + self.frame_size] += frame * self.window
            norm[start:start + self.frame_size] += self.window ** 2
        output /= np.maximum(norm, EPS)
        return output[pad:pad + len(mono)].astype(np.float32)
