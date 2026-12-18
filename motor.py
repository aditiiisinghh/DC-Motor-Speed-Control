"""Armature-controlled DC motor with an ideal PID in unity feedback."""
from dataclasses import dataclass
import argparse
import numpy as np
from scipy.signal import TransferFunction, step

@dataclass(frozen=True)
class Motor:
    inertia: float = 0.01
    damping: float = 0.1
    resistance: float = 1.0
    inductance: float = 0.5
    constant: float = 0.01

    def __post_init__(self):
        if min(self.inertia, self.damping, self.resistance, self.inductance, self.constant) <= 0:
            raise ValueError('Motor parameters must be positive')

    def plant(self):
        denominator = np.polyadd(np.polymul([self.inertia, self.damping],
                                            [self.inductance, self.resistance]), [self.constant ** 2])
        return TransferFunction([self.constant], denominator)

def closed_loop(motor, kp, ki, kd):
    plant = motor.plant()
    numerator = np.polymul(plant.num, [kd, kp, ki])
    denominator = np.polyadd(np.polymul(plant.den, [1, 0]), numerator)
    return TransferFunction(numerator, denominator)

def simulate(system, duration=10, samples=1000):
    if duration <= 0 or samples < 2:
        raise ValueError('Duration and sample count must be positive')
    time = np.linspace(0, duration, samples)
    return step(system, T=time)

def metrics(time, response, target=1.0):
    if target <= 0:
        raise ValueError('Target must be positive')
    outside = np.flatnonzero(np.abs(response - target) > 0.02 * target)
    settling = None if len(outside) and outside[-1] == len(time)-1 else (float(time[outside[-1]+1]) if len(outside) else 0.0)
    return {'peak': float(np.max(response)), 'overshoot_percent': float(max(0, (np.max(response)/target-1)*100)), 'settling_seconds_2pct': settling}

def main():
    import matplotlib.pyplot as plt
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', default='response.png')
    args = parser.parse_args()
    system = closed_loop(Motor(), 20, 40, 1)
    time, response = simulate(system)
    print(metrics(time, response))
    plt.plot(time, response, label='PID closed loop')
    plt.axhline(1, linestyle='--', label='Unit reference')
    plt.xlabel('Time (s)')
    plt.ylabel('Normalized speed')
    plt.legend()
    plt.tight_layout()
    plt.savefig(args.output)

if __name__ == '__main__':
    main()
