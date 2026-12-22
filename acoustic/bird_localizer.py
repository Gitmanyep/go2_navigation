"""YAMNet bird classifier extracted from the supplied bird_localizer.py."""
from __future__ import annotations
import csv
import numpy as np

YAMNET_SAMPLES = 15_600

BIRD_KEYWORDS = {
    "bird", "chirp", "tweet", "squawk", "pigeon", "dove", "coo",
    "crow", "caw", "owl", "hoot", "chicken", "rooster", "cluck",
    "duck", "quack", "goose",
}


def _is_word_char(char: str) -> bool:
    return char.isalnum() or char == "_"


def contains_word(text: str, word: str) -> bool:
    start = 0
    while True:
        pos = text.find(word, start)
        if pos < 0:
            return False
        end = pos + len(word)
        left_ok = pos == 0 or not _is_word_char(text[pos - 1])
        right_ok = end == len(text) or not _is_word_char(text[end])
        if left_ok and right_ok:
            return True
        start = pos + 1


def is_bird_class(name: str) -> bool:
    lower = name.lower()
    return any(contains_word(lower, keyword) for keyword in BIRD_KEYWORDS)


def load_class_names(csv_path: str) -> list[str]:
    with open(csv_path, newline="", encoding="utf-8") as file:
        rows = list(csv.reader(file))
    if not rows:
        raise ValueError(f"empty class map: {csv_path}")

    names: list[str] = []
    for row in rows[1:]:
        if len(row) < 3:
            continue
        names.append(row[2].strip())
    if len(names) != 521:
        raise ValueError(f"expected 521 YAMNet classes, got {len(names)}")
    return names


def create_tflite_interpreter(model_path: str):
    try:
        from ai_edge_litert.interpreter import Interpreter
    except ImportError:
        try:
            from tflite_runtime.interpreter import Interpreter
        except ImportError:
            import tensorflow as tf
            Interpreter = tf.lite.Interpreter

    interpreter = Interpreter(model_path=model_path, num_threads=1)
    interpreter.allocate_tensors()
    return interpreter


class YamnetBirdDetector:
    def __init__(self, model_path: str, class_map_path: str, threshold: float):
        self.interpreter = create_tflite_interpreter(model_path)
        self.input_info = self.interpreter.get_input_details()[0]
        self.output_info = self.interpreter.get_output_details()[0]
        self.class_names = load_class_names(class_map_path)
        self.bird_indices = np.asarray(
            [i for i, name in enumerate(self.class_names) if is_bird_class(name)],
            dtype=np.int32,
        )
        if self.bird_indices.size == 0:
            raise ValueError("no bird-related classes found in class map")
        self.threshold = threshold

    def process(self, mono: np.ndarray) -> tuple[int, str, float] | None:
        if mono.shape != (YAMNET_SAMPLES,):
            raise ValueError(f"YAMNet input must have {YAMNET_SAMPLES} samples")

        input_shape = tuple(int(v) for v in self.input_info["shape"])
        samples = np.asarray(mono, dtype=np.float32)
        if input_shape == (1, YAMNET_SAMPLES):
            samples = samples[None, :]
        elif input_shape != (YAMNET_SAMPLES,):
            raise RuntimeError(f"unsupported YAMNet input shape: {input_shape}")

        self.interpreter.set_tensor(self.input_info["index"], samples)
        self.interpreter.invoke()
        scores = np.asarray(
            self.interpreter.get_tensor(self.output_info["index"]),
            dtype=np.float32,
        ).reshape(-1)
        if scores.size != len(self.class_names):
            raise RuntimeError(f"expected 521 scores, model returned {scores.size}")

        bird_scores = scores[self.bird_indices]
        local_index = int(np.argmax(bird_scores))
        score = float(bird_scores[local_index])
        if score < self.threshold:
            return None
        class_index = int(self.bird_indices[local_index])
        return class_index, self.class_names[class_index], score
