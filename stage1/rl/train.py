"""Train the stage 1 balance policy with PPO on a laptop CPU.

    python train.py                       # 8 M steps
    python train.py --steps 1000000       # a quick look
    python train.py --init policies/stage1.zip      # continue, e.g. after fit.py narrowed the ranges
    tensorboard --logdir runs

The actor is 18 -> 64 tanh -> 64 tanh -> 1, small enough for the ESP32 at 100 Hz (export_policy.py).
"""
import argparse, os, sys, time
import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor
from stable_baselines3.common.callbacks import BaseCallback

HERE = os.path.dirname(os.path.abspath(__file__))


def make(seed):
    def f():
        sys.path.insert(0, HERE)
        from env import Stage1Env
        return Stage1Env(randomize=True, seed=seed)
    return f


class Progress(BaseCallback):
    def __init__(self):
        super().__init__(); self.buf = []; self.t0 = time.time()
    def _on_step(self):
        for info, done in zip(self.locals['infos'], self.locals['dones']):
            if done:
                n = max(1, info['episode']['l'])
                self.buf.append((info['up_time'], float(info['fell']), info['episode']['r'], np.sqrt(info['du'] / n), abs(info['x_err'])))
        return True
    def _on_rollout_end(self):
        if len(self.buf) > 20:
            b = np.array(self.buf[-300:])
            for k, v in zip(('up_s', 'fell', 'return', 'du', 'x_err'), b.mean(0)):
                self.logger.record(f's1/{k}', float(v))
            print(f'{self.num_timesteps:>10,d} steps {time.time() - self.t0:5.0f}s  return {b[:, 2].mean():7.1f}  upright {b[:, 0].mean():4.1f} s/10  '
                  f'fell {b[:, 1].mean():.2f}  command change rms {b[:, 3].mean():.3f}  off target {b[:, 4].mean():.2f} m', flush=True)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--steps', type=int, default=8_000_000)
    ap.add_argument('--envs', type=int, default=max(2, (os.cpu_count() or 4) - 2))
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--init')
    ap.add_argument('--out', default=os.path.join(HERE, 'policies', 'stage1'))
    args = ap.parse_args()
    env = VecMonitor(SubprocVecEnv([make(args.seed * 100 + i) for i in range(args.envs)]))
    model = PPO('MlpPolicy', env, n_steps=2048, batch_size=4096, n_epochs=8, gamma=0.995, gae_lambda=0.95,
                learning_rate=3e-4, ent_coef=0.0, clip_range=0.2, max_grad_norm=0.5,
                policy_kwargs=dict(net_arch=dict(pi=[64, 64], vf=[128, 128]), log_std_init=-1.0),
                tensorboard_log=os.path.join(HERE, 'runs'), device='cpu', seed=args.seed, verbose=0)
    if args.init:
        model.set_parameters(args.init, exact_match=False, device='cpu')
    model.learn(args.steps, callback=[Progress()], tb_log_name='stage1')
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    model.save(args.out)
    print('saved', args.out + '.zip')
