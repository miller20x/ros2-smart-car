#!/usr/bin/env python3
"""TD3 training script for ROS 2 Humble Gazebo simulation."""

import argparse
import os
import time

import numpy as np
import rclpy
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.tensorboard import SummaryWriter

from rl_navigation_pkg.replay_buffer import ReplayBuffer
from rl_navigation_pkg.robot_env import RobotEnv


def evaluate(network, env, epoch, eval_episodes=10):
    avg_reward = 0.0
    col = 0
    for _ in range(eval_episodes):
        count = 0
        state = env.reset()
        done = False
        while not done and count < 501:
            action = network.get_action(np.array(state))
            a_in = [(action[0] + 1.0) / 2.0, action[1]]
            state, reward, done, _ = env.step(a_in)
            avg_reward += reward
            count += 1
            if reward < -90:
                col += 1
    avg_reward /= eval_episodes
    avg_col = col / eval_episodes
    print('..............................................')
    print(f'Average Reward over {eval_episodes} Eval Episodes, Epoch {epoch}: {avg_reward:.3f}, col={avg_col:.3f}')
    print('..............................................')
    return avg_reward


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


class Critic(nn.Module):
    def __init__(self, state_dim, action_dim):
        super().__init__()
        self.layer_1 = nn.Linear(state_dim, 800)
        self.layer_2_s = nn.Linear(800, 600)
        self.layer_2_a = nn.Linear(action_dim, 600)
        self.layer_3 = nn.Linear(600, 1)

        self.layer_4 = nn.Linear(state_dim, 800)
        self.layer_5_s = nn.Linear(800, 600)
        self.layer_5_a = nn.Linear(action_dim, 600)
        self.layer_6 = nn.Linear(600, 1)

    def forward(self, s, a):
        s1 = F.relu(self.layer_1(s))
        s1 = F.relu(self.layer_2_s(s1) + self.layer_2_a(a))
        q1 = self.layer_3(s1)

        s2 = F.relu(self.layer_4(s))
        s2 = F.relu(self.layer_5_s(s2) + self.layer_5_a(a))
        q2 = self.layer_6(s2)
        return q1, q2


class TD3:
    def __init__(self, state_dim, action_dim, max_action, device):
        self.device = device
        self.actor = Actor(state_dim, action_dim).to(device)
        self.actor_target = Actor(state_dim, action_dim).to(device)
        self.actor_target.load_state_dict(self.actor.state_dict())
        self.actor_optimizer = torch.optim.Adam(self.actor.parameters())

        self.critic = Critic(state_dim, action_dim).to(device)
        self.critic_target = Critic(state_dim, action_dim).to(device)
        self.critic_target.load_state_dict(self.critic.state_dict())
        self.critic_optimizer = torch.optim.Adam(self.critic.parameters())

        self.max_action = max_action
        self.writer = SummaryWriter()
        self.iter_count = 0

    def get_action(self, state):
        state_t = torch.FloatTensor(state.reshape(1, -1)).to(self.device)
        return self.actor(state_t).cpu().data.numpy().flatten()

    def train(
        self,
        replay_buffer,
        iterations,
        batch_size=40,
        discount=0.99999,
        tau=0.005,
        policy_noise=0.2,
        noise_clip=0.5,
        policy_freq=2,
    ):
        if iterations <= 0:
            return
        av_Q = 0.0
        max_Q = -np.inf
        av_loss = 0.0
        for it in range(iterations):
            batch_states, batch_actions, batch_rewards, batch_dones, batch_next_states = (
                replay_buffer.sample_buffer(batch_size)
            )
            state = torch.FloatTensor(batch_states).to(self.device)
            next_state = torch.FloatTensor(batch_next_states).to(self.device)
            action = torch.FloatTensor(batch_actions).to(self.device)
            reward = torch.FloatTensor(batch_rewards).unsqueeze(1).to(self.device)
            done = torch.FloatTensor(batch_dones).unsqueeze(1).to(self.device)

            next_action = self.actor_target(next_state)
            noise = torch.randn_like(next_action).mul(policy_noise).clamp(-noise_clip, noise_clip)
            next_action = (next_action + noise).clamp(-self.max_action, self.max_action)

            target_Q1, target_Q2 = self.critic_target(next_state, next_action)
            target_Q = torch.min(target_Q1, target_Q2)
            av_Q += float(torch.mean(target_Q).item())
            max_Q = max(max_Q, float(torch.max(target_Q).item()))
            target_Q = reward + ((1.0 - done) * discount * target_Q).detach()

            current_Q1, current_Q2 = self.critic(state, action)
            loss = F.mse_loss(current_Q1, target_Q) + F.mse_loss(current_Q2, target_Q)

            self.critic_optimizer.zero_grad()
            loss.backward()
            self.critic_optimizer.step()

            if it % policy_freq == 0:
                actor_loss = -self.critic(state, self.actor(state))[0].mean()
                self.actor_optimizer.zero_grad()
                actor_loss.backward()
                self.actor_optimizer.step()

                for param, target_param in zip(self.actor.parameters(), self.actor_target.parameters()):
                    target_param.data.copy_(tau * param.data + (1.0 - tau) * target_param.data)
                for param, target_param in zip(self.critic.parameters(), self.critic_target.parameters()):
                    target_param.data.copy_(tau * param.data + (1.0 - tau) * target_param.data)

            av_loss += float(loss.item())

        self.iter_count += 1
        self.writer.add_scalar('loss', av_loss / iterations, self.iter_count)
        self.writer.add_scalar('Av. Q', av_Q / iterations, self.iter_count)
        self.writer.add_scalar('Max. Q', max_Q, self.iter_count)

    def save(self, filename, directory):
        torch.save(self.actor.state_dict(), os.path.join(directory, f'{filename}_actor.pth'))
        torch.save(self.critic.state_dict(), os.path.join(directory, f'{filename}_critic.pth'))

    def load(self, filename, directory):
        self.actor.load_state_dict(
            torch.load(os.path.join(directory, f'{filename}_actor.pth'), map_location=self.device)
        )
        self.critic.load_state_dict(
            torch.load(os.path.join(directory, f'{filename}_critic.pth'), map_location=self.device)
        )


def main():
    parser = argparse.ArgumentParser(description='Train TD3 agent in ROS 2 Humble Gazebo')
    parser.add_argument('--env-dim', type=int, default=20)
    parser.add_argument('--model-dir', type=str, default='./pytorch_models')
    parser.add_argument('--results-dir', type=str, default='./results')
    parser.add_argument('--model-name', type=str, default='TD3_robot')
    parser.add_argument('--load-model', action='store_true')
    parser.add_argument('--max-timesteps', type=int, default=5000000)
    args = parser.parse_args()

    device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    seed = 0
    eval_freq = 5000
    max_ep = 500
    eval_ep = 10
    expl_noise = 1.0
    expl_decay_steps = 500000
    expl_min = 0.1
    batch_size = 40
    discount = 0.99999
    tau = 0.005
    policy_noise = 0.2
    noise_clip = 0.5
    policy_freq = 2
    buffer_size = 1000000
    random_near_obstacle = True

    os.makedirs(args.results_dir, exist_ok=True)
    os.makedirs(args.model_dir, exist_ok=True)

    rclpy.init()
    env = RobotEnv(environment_dim=args.env_dim, use_laser=True)
    try:
        time.sleep(2.0)
        torch.manual_seed(seed)
        np.random.seed(seed)

        state_dim = args.env_dim + 4
        action_dim = 2
        max_action = 1.0

        network = TD3(state_dim, action_dim, max_action, device)
        replay_buffer = ReplayBuffer(buffer_size, state_dim, action_dim)

        if args.load_model:
            try:
                network.load(args.model_name, args.model_dir)
                print(f'Loaded model {args.model_name} from {args.model_dir}')
            except Exception as exc:
                print(f'Could not load stored model ({exc}); starting fresh.')

        evaluations = []
        timestep = 0
        timesteps_since_eval = 0
        episode_num = 0
        episode_timesteps = 0
        episode_reward = 0.0
        done = True
        epoch = 1
        count_rand_actions = 0
        random_action = np.zeros(2, dtype=np.float32)
        state = None

        print('Starting TD3 training...')
        while timestep < args.max_timesteps and rclpy.ok():
            if done:
                if timestep != 0 and episode_timesteps > 0:
                    network.train(
                        replay_buffer,
                        episode_timesteps,
                        batch_size,
                        discount,
                        tau,
                        policy_noise,
                        noise_clip,
                        policy_freq,
                    )

                if timesteps_since_eval >= eval_freq:
                    print('Validating')
                    timesteps_since_eval %= eval_freq
                    evaluations.append(evaluate(network, env, epoch, eval_episodes=eval_ep))
                    network.save(args.model_name, args.model_dir)
                    np.save(os.path.join(args.results_dir, args.model_name), evaluations)
                    epoch += 1

                state = env.reset()
                done = False
                episode_reward = 0.0
                episode_timesteps = 0
                episode_num += 1

            if expl_noise > expl_min:
                expl_noise -= (1.0 - expl_min) / expl_decay_steps

            action = network.get_action(np.array(state))
            action = (action + np.random.normal(0, expl_noise, size=action_dim)).clip(
                -max_action, max_action
            )

            if random_near_obstacle:
                if (
                    np.random.uniform(0, 1) > 0.85
                    and np.min(state[: args.env_dim]) < 0.6
                    and count_rand_actions < 1
                ):
                    count_rand_actions = np.random.randint(8, 15)
                    random_action = np.random.uniform(-1, 1, 2)
                if count_rand_actions > 0:
                    count_rand_actions -= 1
                    action = random_action.copy()
                    action[0] = -1.0

            a_in = [(action[0] + 1.0) / 2.0, action[1]]
            next_state, reward, done, _ = env.step(a_in)
            done_bool = 0 if episode_timesteps + 1 == max_ep else int(done)
            done = 1 if episode_timesteps + 1 == max_ep else int(done)
            episode_reward += reward

            replay_buffer.store_transition(state, action, reward, next_state, done_bool)
            state = next_state
            episode_timesteps += 1
            timestep += 1
            timesteps_since_eval += 1

            if timestep % 1000 == 0:
                print(f'Timestep: {timestep}, Episode: {episode_num}, Reward: {episode_reward:.2f}')

        evaluations.append(evaluate(network, env, epoch, eval_episodes=eval_ep))
        network.save(args.model_name, args.model_dir)
        np.save(os.path.join(args.results_dir, args.model_name), evaluations)
        print('Training completed!')
    except KeyboardInterrupt:
        print('Training interrupted by user.')
    finally:
        env.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
