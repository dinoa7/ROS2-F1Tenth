"""Run a trained policy with nothing but NumPy.

Training needs PyTorch. Driving does not: the trained network is a small
fully connected one, and its weights are exported to an .npz file that this
class reads. The file also carries a few (observation, action) pairs computed
by PyTorch at export time, so a test can prove this code gives the same
answers.
"""
import numpy as np


class NumpyPolicy:
    """tanh MLP: observation -> action in [-1, 1]^2 (the mean of the trained policy)."""

    def __init__(self, weights, biases):
        if len(weights) != len(biases) or not weights:
            raise ValueError('need one bias per weight matrix')
        for (w, b), nxt in zip(zip(weights, biases), list(weights[1:]) + [None]):
            if w.shape[0] != b.shape[0] or (nxt is not None and nxt.shape[1] != w.shape[0]):
                raise ValueError('layer shapes do not chain')
        self.weights = [np.asarray(w, dtype=np.float64) for w in weights]
        self.biases = [np.asarray(b, dtype=np.float64) for b in biases]

    @property
    def observation_size(self):
        return self.weights[0].shape[1]

    @classmethod
    def load(cls, path):
        with np.load(path) as data:
            count = int(data['layers'])
            return cls([data[f'w{i}'] for i in range(count)],
                       [data[f'b{i}'] for i in range(count)])

    def act(self, observation):
        x = np.asarray(observation, dtype=np.float64)
        if x.shape != (self.observation_size,):
            raise ValueError(f'expected {self.observation_size} inputs, got {x.shape}')
        for w, b in zip(self.weights[:-1], self.biases[:-1]):
            x = np.tanh(w @ x + b)
        return np.clip(self.weights[-1] @ x + self.biases[-1], -1.0, 1.0)


def reference_cases(path):
    """(observations, actions) saved by the exporter for the parity test."""
    with np.load(path) as data:
        return data['reference_observations'], data['reference_actions']
