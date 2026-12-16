"""Determine mass, centre of gravity, size and yaw inertia for the car_model.yaml"""

import math
from forza_config_ros.config import car_config_dir
from .utils import ask, update_yaml


def run(args) -> None:

    # Mass, wheelbase and centre of gravity
    print('Place car fully equipped (sensors, batteries etc) on the corner scales.\n')
    fl, fr = ask('front left [kg]'), ask('front right [kg]')
    rl, rr = ask('rear left [kg]'), ask('rear right [kg]')
    wheelbase = ask('Wheelbase length (measure from front wheel nut to rear wheel nut) [m]')
    width = ask('Width at the widest point [m]')
    length = ask('Length, bumper to bumper [m]')

    m = fl + fr + rl + rr
    m_front = fl + fr
    m_rear = rl + rr
    lr = wheelbase * m_front / m
    lf = wheelbase - lr
    left = (fl + rl) / m
    print(f'  mass {m:.3f} kg, front {m_front / m:.1%}, left {left:.1%}')
    if abs(left - 0.5) > 0.02:
        print('  WARNING: CoG more than 2 % off the centre line; the single track model assumes it is centred')

    # Using the moments to determine the height of the center of gravity:
    # Level: m · cog_dist_to_front = m_rear_level · wheelbase => cos(θ) · m · cog_dist_to_front = cos(θ) · m_rear_level · wheelbase
    # Tilted: m · (cog_dist_to_front · cos(θ) - cog_height · sin(θ)) = m_rear_tilted · wheelbase · cos(θ)
    # => cog_height = ((m_rear_level - m_rear_tilted) · wheelbase · cos(θ)) / (m · sin(θ))
    print('\nTilt test: raise both rear wheels (WITH corner pads) by H, front pads stay on the floor.\n')
    lift = ask('rear lift H [m]')
    r_wheel = ask('loaded wheel radius [m]')
    m_rear_tilted = ask('rear left + rear right with the rear raised [kg]')
    theta = math.asin(lift / wheelbase)
    # Height is measured from the axle not floor (+ r_wheel)
    h_cg = r_wheel + (m_rear - m_rear_tilted) * wheelbase * math.cos(theta) / (m * math.sin(theta))
    print(f'  h_cg {h_cg:.3f} m')

    if input('\nMeasure Iz with the pendulum? Otherwise it is estimated as m*lf*lr [y/N]: ').lower() == 'y':
        # Bifilar pendulum: T = (4π/d)·√(I·L/(m·g))
        print('Pendulum for Iz:\n'
              '  - hang the car level from two equal vertical strings, ~1 m long\n'
              f'  - tie them on the centre line, symmetric about the CoG ({lr:.3f} m in front of the rear axle), 20-30 cm apart\n'
              '  - twist it gently (< 10 deg) and let go: it should rotate, not swing\n'
              '  - time 20 full oscillations (there and back = 1)\n')
        string_length = ask('string length L, pivot to car [m]')
        spacing = ask('string spacing d at the car [m]')
        n = 20
        period = ask(f'time for {n} oscillations [s]') / n
        Iz = m * 9.81 * spacing**2 * period**2 / (16 * math.pi**2 * string_length)
        print(f'  T {period:.3f} s, Iz {Iz:.4f} kg m^2')
    else:
        # Treat the car as two point masses, one on each axle: I = mr^2
        Iz = m_front * lf ** 2 + m_rear * lr ** 2
        print(f'  Iz {Iz:.4f} kg m^2 (estimate, +-30 %: measure it before tuning the MPC)')

    update_yaml(car_config_dir(args.car) / 'car_model.yaml', {
        'm': round(m, 3), 'lf': round(lf, 4), 'lr': round(lr, 4), 'wheelbase': wheelbase,
        'width_m': width, 'length_m': length, 'h_cg': round(h_cg, 4), 'Iz': round(Iz, 5),
    })
