# DC Motor Speed Control

Simulate a linear armature-controlled DC motor with an ideal PID controller and unity feedback.

## Getting started

Prerequisites include Python 3.12 or newer. Run the following from the repository root.

```sh
python -m pip install -r requirements.txt
python motor.py --output response.png
```

## Usage

![Simulated PID speed response](response.png)

The plant is K / ((Js + b)(Ls + R) + K²). The PID is Kp + Ki/s + Kd·s. The CLI plots a unit-step speed response and reports peak, overshoot and 2% settling time. Parameters are illustrative SI values. The model omits saturation and nonlinear effects.

## Architecture

motor.py defines motor parameters, transfer functions, simulation and response metrics. tests/ checks stability and response for the example gains.

## Verification

```sh
python -m pytest
```

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md) for local checks and issue guidance.

## License and attribution

Code is available under the [MIT License](LICENSE). Dependencies retain their respective licenses. This is an independent educational implementation by Aditi Singh.
