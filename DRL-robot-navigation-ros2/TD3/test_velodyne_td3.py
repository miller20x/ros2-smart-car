import os
import time

import numpy as np
import rclpy
import torch
import torch.nn as nn
import torch.nn.functional as F

from velodyne_env import GazeboEnv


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


class TD3:
    def __init__(self, state_dim, action_dim, device):
        self.device = device
        self.actor = Actor(state_dim, action_dim).to(device)

    def get_action(self, state):
        state_t = torch.FloatTensor(state.reshape(1, -1)).to(self.device)
        return self.actor(state_t).cpu().data.numpy().flatten()

    def load(self, filename, directory):
        self.actor.load_state_dict(
            torch.load(os.path.join(directory, f'{filename}_actor.pth'), map_location=self.device)
        )
        self.actor.eval()


def main():
    device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    seed = 0
    max_ep = 500
    file_name = 'TD3_velodyne'

    rclpy.init()
    environment_dim = 20
    robot_dim = 4
    env = GazeboEnv('multi_robot_scenario.launch.py', environment_dim)
    try:
        time.sleep(3.0)
        torch.manual_seed(seed)
        np.random.seed(seed)

        network = TD3(environment_dim + robot_dim, 2, device)
        network.load(file_name, './pytorch_models')

        episode_timesteps = 0
        state = env.reset()
        while rclpy.ok():
            action = network.get_action(np.array(state))
            a_in = [(action[0] + 1.0) / 2.0, action[1]]
            next_state, _, done, _ = env.step(a_in)
            done = 1 if episode_timesteps + 1 == max_ep else int(done)
            if done:
                state = env.reset()
                episode_timesteps = 0
            else:
                state = next_state
                episode_timesteps += 1
    except KeyboardInterrupt:
        print('Testing interrupted.')
    finally:
        env.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
