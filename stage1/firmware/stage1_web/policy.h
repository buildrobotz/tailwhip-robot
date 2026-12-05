// Placeholder: no trained policy. Run stage1/rl/export_policy.py.
// obs(18) -> 64 tanh -> 64 tanh -> 1, output clipped to [-1, 1]. Inputs: rl/env.py.
#pragma once
#define S1_OBS 18
#define S1_HID 64
#define S1_POLICY_PLACEHOLDER 1
static const float S1_W0[1][18] = {0.00000000e+00f, 0.00000000e+00f, 0.00000000e+00f, 0.00000000e+00f, 0.00000000e+00f, 0.00000000e+00f, 0.00000000e+00f, 0.00000000e+00f, 0.00000000e+00f, 0.00000000e+00f, 0.00000000e+00f, 0.00000000e+00f, 0.00000000e+00f, 0.00000000e+00f, 0.00000000e+00f, 0.00000000e+00f, 0.00000000e+00f, 0.00000000e+00f};
static const float S1_B0[1] = {0.00000000e+00f};
static const float S1_W1[1][1] = {0.00000000e+00f};
static const float S1_B1[1] = {0.00000000e+00f};
static const float S1_W2[1][1] = {0.00000000e+00f};
static const float S1_B2[1] = {0.00000000e+00f};
