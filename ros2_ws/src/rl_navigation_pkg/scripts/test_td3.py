#!/usr/bin/env python3
"""TD3 testing script for ROS 2 Humble Gazebo simulation."""

import argparse
import os
import time

import numpy as np
import rclpy
import torch
import torch.nn as nn
import torch.nn.functional as F

from rl_navigation_pkg.robot_env import RobotEnv


class Actor(nn.Module):
    def __init__(self, state_dim, action_dim):
        super().__init__()
        self.layer_1 = nn.Linear(state_dim, 800)
        self.layer_2 = nn.Linear(800, 600)
        self.layer_3 = nn.Linear(600, action_dim)
        self.tanh = nn.Tanh()

    def forward(self, s):
        s = F.relu(self.layer_1(s))
        s = F.relu(self.layer_2(s))
        return self.tanh(self.layer_3(s))


class TD3Tester:
    def __init__(self, state_dim, action_dim, device):
        self.device = device
        self.actor = Actor(state_dim, action_dim).to(device)

    def get_action(self, state):
        state_t = torch.FloatTensor(state.reshape(1, -1)).to(self.device)
        return self.actor(state_t).cpu().data.numpy().flatten()

    def load(self, filename, directory):
        path = os.path.join(directory, f'{filename}_actor.pth')
        self.actor.load_state_dict(torch.load(path, map_location=self.device))
        self.actor.eval()


def main():
    parser = argparse.ArgumentParser(description='Test trained TD3 agent in ROS 2 Humble Gazebo')
    parser.add_argument('--env-dim', type=int, default=20)
    parser.add_argument('--model-dir', type=str, default='./pytorch_models')
    parser.add_argument('--model-name', type=str, default='TD3_robot')
    args = parser.parse_args()

    device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    seed = 0
    max_ep = 500

    rclpy.init()
    env = RobotEnv(environment_dim=args.env_dim, use_laser=True)
    try:
        time.sleep(2.0)
        torch.manual_seed(seed)
        np.random.seed(seed)

        network = TD3Tester(args.env_dim + 4, 2, device)
        network.load(args.model_name, args.model_dir)
        print('Model loaded successfully! Starting testing...')

        episode_timesteps = 0
        state = env.reset()
        while rclpy.ok():
            action = network.get_action(np.array(state))
            a_in = [(action[0] + 1.0) / 2.0, action[1]]
            next_state, reward, done, target = env.step(a_in)
            done = 1 if episode_timesteps + 1 == max_ep else int(done)
            if done:
                print(f'Episode completed. Reward: {reward:.2f}, Target reached: {target}')
                state = env.reset()
                episode_timesteps = 0
            else:
                state = next_state
                episode_timesteps += 1
    except KeyboardInterrupt:
        print('Testing stopped by user.')
    finally:
        env.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
