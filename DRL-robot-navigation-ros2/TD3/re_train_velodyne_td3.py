import os
import time

import numpy as np
import rclpy
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.tensorboard import SummaryWriter

from replay_buffer import ReplayBuffer
from velodyne_env import GazeboEnv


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
    print(f'Average Reward over {eval_episodes} Evaluation Episodes, Epoch {epoch}: {avg_reward:.3f}, {avg_col:.3f}')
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
        batch_size=100,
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
                replay_buffer.sample_batch(batch_size)
            )
            state = torch.FloatTensor(batch_states).to(self.device)
            next_state = torch.FloatTensor(batch_next_states).to(self.device)
            action = torch.FloatTensor(batch_actions).to(self.device)
            reward = torch.FloatTensor(batch_rewards).to(self.device)
            done = torch.FloatTensor(batch_dones).to(self.device)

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

    def save_full_state(self, filename, directory, timestep, epoch, evaluations, expl_noise):
        self.save(filename, directory)
        torch.save({
            'timestep': int(timestep),
            'epoch': int(epoch),
            'evaluations': evaluations,
            'expl_noise': float(expl_noise),
        }, os.path.join(directory, f'{filename}_training_state.pt'))

    def load(self, filename, directory):
        self.actor.load_state_dict(
            torch.load(os.path.join(directory, f'{filename}_actor.pth'), map_location=self.device)
        )
        self.critic.load_state_dict(
            torch.load(os.path.join(directory, f'{filename}_critic.pth'), map_location=self.device)
        )

    def load_full_state(self, filename, directory):
        self.load(filename, directory)
        state_path = os.path.join(directory, f'{filename}_training_state.pt')
        if os.path.exists(state_path):
            ckpt = torch.load(state_path, map_location=self.device)
            return ckpt['timestep'], ckpt['epoch'], ckpt['evaluations'], ckpt['expl_noise']
        return None, None, None, None


def main():
    device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    seed = 0
    eval_freq = int(5e3)
    max_ep = 500
    eval_ep = 10
    max_timesteps = int(5e6)
    expl_noise = 1.0
    expl_decay_steps = 500000
    expl_min = 0.1
    batch_size = 40
    discount = 0.99999
    tau = 0.005
    policy_noise = 0.2
    noise_clip = 0.5
    policy_freq = 2
    buffer_size = int(1e6)
    file_name = 'TD3_velodyne'
    save_model = True
    load_model = True
    random_near_obstacle = True

    os.makedirs('./results', exist_ok=True)
    if save_model:
        os.makedirs('./pytorch_models', exist_ok=True)

    rclpy.init()
    environment_dim = 20
    robot_dim = 4
    env = GazeboEnv('multi_robot_scenario.launch.py', environment_dim)
    try:
        time.sleep(3.0)
        torch.manual_seed(seed)
        np.random.seed(seed)

        network = TD3(environment_dim + robot_dim, 2, 1.0, device)
        replay_buffer = ReplayBuffer(buffer_size, seed)

        evaluations = []
        timestep = 0
        timesteps_since_eval = 0
        episode_timesteps = 0
        done = True
        epoch = 1
        count_rand_actions = 0
        random_action = np.zeros(2, dtype=np.float32)
        state = None

        if load_model:
            try:
                lt, le, lev, ln = network.load_full_state(file_name, './pytorch_models')
                if lt is not None:
                    timestep = int(lt)
                    epoch = int(le)
                    evaluations = list(lev)
                    expl_noise = float(ln)
                    timesteps_since_eval = int(timestep % eval_freq)
                    print(f'Resumed training state: timestep={timestep}, epoch={epoch}, expl_noise={expl_noise:.4f}')
                else:
                    eval_file = f'./results/{file_name}.npy'
                    if os.path.exists(eval_file):
                        evaluations = np.load(eval_file).tolist()
                        timestep = len(evaluations) * eval_freq
                        epoch = len(evaluations)
                        expl_noise = max(expl_min, 1.0 - ((1.0 - expl_min) / expl_decay_steps) * timestep)
                        print(f'Resumed from model + eval history: timestep={timestep}, epoch={epoch}')
            except Exception as exc:
                print(f'Failed to load checkpoint ({exc}); starting fresh.')

        while timestep < max_timesteps and rclpy.ok():
            if done:
                if timestep != 0 and episode_timesteps > 0:
                    network.train(
                        replay_buffer, episode_timesteps, batch_size, discount,
                        tau, policy_noise, noise_clip, policy_freq,
                    )

                if timesteps_since_eval >= eval_freq:
                    print('Validating')
                    timesteps_since_eval = 0
                    avg_reward = evaluate(network, env, epoch, eval_episodes=eval_ep)
                    evaluations.append(avg_reward)
                    if save_model:
                        network.save_full_state(
                            file_name, './pytorch_models', timestep, epoch, evaluations, expl_noise
                        )
                        np.save(f'./results/{file_name}', np.array(evaluations))
                    epoch += 1

                state = env.reset()
                done = False
                episode_timesteps = 0

            if expl_noise > expl_min:
                expl_noise -= (1.0 - expl_min) / expl_decay_steps

            action = network.get_action(np.array(state))
            action = (action + np.random.normal(0, expl_noise, size=2)).clip(-1.0, 1.0)

            if random_near_obstacle:
                if (
                    np.random.uniform(0, 1) > 0.85
                    and np.min(state[4:-8]) < 0.6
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

            replay_buffer.add(state, action, reward, done_bool, next_state)
            state = next_state
            episode_timesteps += 1
            timestep += 1
            timesteps_since_eval += 1

        avg_reward = evaluate(network, env, epoch, eval_episodes=eval_ep)
        evaluations.append(avg_reward)
        if save_model:
            network.save_full_state(
                file_name, './pytorch_models', timestep, epoch, evaluations, expl_noise
            )
            np.save(f'./results/{file_name}', np.array(evaluations))
    except KeyboardInterrupt:
        print('Training interrupted.')
    finally:
        env.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
