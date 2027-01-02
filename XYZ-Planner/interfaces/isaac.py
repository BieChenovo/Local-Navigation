"""Translate the three body velocity commands to the mixed policy observation."""

# go2_rl_lab 6c95d9f, tasks/mixed/env_cfg.py SingleObsCfg.velocity_commands
SCALES = (0.5, 1.0, 1.0)


def encode_command(frame, command):
    for i, (value, scale) in enumerate(zip(command, SCALES)):
        frame[0, 6 + i] = float(value) * scale
