"""Hardware-only interleaved capture. Never remap channels or recover across an xrun."""
import ctypes as c
import re
import time

import numpy as np
from scipy import signal

from .music import FS, N_CHANNELS


def library():
    lib = c.CDLL('libasound.so.2')
    ptr, integer, uint = c.c_void_p, c.c_int, c.c_uint
    lib.snd_pcm_open.argtypes = [c.POINTER(ptr), c.c_char_p, integer, integer]
    lib.snd_pcm_format_value.argtypes = [c.c_char_p]
    lib.snd_pcm_hw_params_malloc.argtypes = [c.POINTER(ptr)]
    lib.snd_pcm_hw_params_any.argtypes = [ptr, ptr]
    lib.snd_pcm_hw_params_test_format.argtypes = [ptr, ptr, integer]
    lib.snd_pcm_hw_params_free.argtypes = [ptr]
    lib.snd_pcm_hw_params_free.restype = None
    lib.snd_pcm_set_params.argtypes = [ptr, integer, integer, uint, uint, integer, uint]
    lib.snd_pcm_start.argtypes = [ptr]
    lib.snd_pcm_readi.argtypes = [ptr, ptr, c.c_ulong]
    lib.snd_pcm_readi.restype = c.c_long
    lib.snd_pcm_delay.argtypes = [ptr, c.POINTER(c.c_long)]
    lib.snd_pcm_close.argtypes = [ptr]
    lib.snd_strerror.argtypes = [integer]
    lib.snd_strerror.restype = c.c_char_p
    return lib


def pcm_format(lib, pcm):
    params = c.c_void_p()
    if lib.snd_pcm_hw_params_malloc(c.byref(params)) < 0:
        raise MemoryError('ALSA hardware parameters')
    try:
        if lib.snd_pcm_hw_params_any(pcm, params) < 0:
            raise RuntimeError('Cannot query PCM formats')
        for name, width in [('S24_3LE', 3), ('S16_LE', 2), ('S32_LE', 4), ('S24_LE', 4)]:
            code = lib.snd_pcm_format_value(name.encode())
            if code >= 0 and lib.snd_pcm_hw_params_test_format(pcm, params, code) == 0:
                return code, name, width
        raise RuntimeError('Unsupported PCM format')
    finally:
        lib.snd_pcm_hw_params_free(params)


def decode_pcm(data, name):
    if name == 'S16_LE':
        return data.view('<i2').reshape(-1, N_CHANNELS).astype(np.float32) / 32768.
    if name == 'S24_3LE':
        # Align the sign bit with bit 31 before reinterpreting the packed bytes.
        aligned = np.zeros((*data.shape[:2], 4), dtype=np.uint8)
        aligned[:, :, 1:] = data
        data = aligned
    signed = data.view('<i4').reshape(-1, N_CHANNELS)
    if name == 'S24_LE':
        signed = signed << 8
    return signed.astype(np.float32) / 2147483648.


def capture(device, rate, hop):
    if not re.fullmatch(r'hw:(?:CARD=)?[\w-]+,(?:DEV=)?[0-9]+', device):
        raise ValueError('Use an ALSA hardware PCM such as hw:2,0')
    if rate not in (FS, 3*FS):
        raise ValueError('Expected 16000 or 48000 Hz')
    lib = library()

    def check(result):
        if result < 0:
            raise OSError(lib.snd_strerror(result).decode())
        return result

    factor = rate // FS
    latency = 0.
    if factor > 1:
        taps = signal.firwin(193, 7500, fs=rate)
        history = np.zeros((len(taps)-1, N_CHANNELS))
        latency = (len(taps)-1) / (2*rate)
    pcm = c.c_void_p()
    delay = c.c_long()
    # ALSA enums from pcm.h: capture, RW_INTERLEAVED.
    check(lib.snd_pcm_open(c.byref(pcm), device.encode(), 1, 0))
    try:
        code, name, width = pcm_format(lib, pcm)
        # Allow scheduling jitter without renewing the measured sample age.
        check(lib.snd_pcm_set_params(pcm, code, 3, N_CHANNELS, rate, 0, 400000))
        print('ALSA', device, name, rate, N_CHANNELS, flush=True)
        data = np.empty((hop * factor, N_CHANNELS, width), dtype=np.uint8)
        # snd_pcm_set_params can set start_threshold to the entire buffer
        # (larger than one hop). An 800-frame read won't trigger capture.
        check(lib.snd_pcm_start(pcm))
        while True:
            count = check(lib.snd_pcm_readi(pcm, data.ctypes.data, len(data)))
            read_at = time.monotonic()
            check(lib.snd_pcm_delay(pcm, c.byref(delay)))
            if count != len(data) or delay.value < 0:
                raise RuntimeError('Incomplete capture or invalid ALSA delay')
            end = read_at - delay.value/rate - latency
            block = decode_pcm(data, name)
            if factor > 1:
                block, history = signal.lfilter(taps, [1.], block, axis=0, zi=history)
                block = block[::factor].astype(np.float32)
            yield end, block
    finally:
        lib.snd_pcm_close(pcm)
