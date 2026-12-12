"""Isolated value-clipping candidate; frozen historical updater stays unchanged.

The candidate clips changes to the normalized Critic head relative to its
collection-time output. ValueNorm still changes return target coordinates; this
is not PopArt and does not promise invariant raw predictions across updates.
The short override keeps the historical experiment source pins reproducible.
If adopted, consolidate the shared update after preserving historical code.
"""
from __future__ import annotations

import torch
from torch import nn
from torch.nn import functional as F

from simpleflight_lab.ppo import ACTION_DIM, log_prob
from .recurrent_full_task import RecurrentPPO

VARIANT = "collection-head-value-clip-v1"


class CollectionValueClipPPO(RecurrentPPO):
    def update(self, batch):
        batch = batch.to(self.device)
        batch.validate()
        k, cfg = batch.burn_in, self.settings
        valid = batch.valid[k:]
        advantage = batch.advantages[k:][valid]
        normalized = (advantage - advantage.mean()) / (advantage.std(unbiased=False) + 1e-8)
        advantages = torch.zeros_like(batch.advantages[k:])
        advantages[valid] = normalized
        # Clip optimizer changes in the coordinates of the collected head output.
        # New ValueNorm statistics apply to targets, not to this stored anchor.
        old_values = self.normalizer.normalize(batch.old_values_raw[k:, :, None]).squeeze(-1)
        self.normalizer.update(batch.returns_raw[k:][valid].unsqueeze(-1))
        targets = self.normalizer.normalize(batch.returns_raw[k:, :, None]).squeeze(-1)
        with torch.no_grad():
            ids = torch.arange(batch.observations.shape[1], device=self.device)
            before = self._sequence(self.critic, batch, ids).squeeze(-1)
            offset = (before-old_values)[valid]
            self.clip_diagnostics = dict(
                initial_max_head_offset=float(offset.abs().max()),
                initial_outside_clip=int((offset.abs() > cfg.clip).sum()),
                valid_tokens=int(valid.sum()))
            if self.clip_diagnostics["initial_max_head_offset"] > 1e-4:
                raise ValueError("Value clip anchor differs from the fresh collected Critic")
        metrics = []
        # Shuffle only sequence columns, never their timesteps.
        for _ in range(cfg.epochs):
            order = torch.randperm(batch.observations.shape[1], device=self.device)
            for ids in order.tensor_split(min(cfg.minibatches, len(order))):
                mask = valid[:, ids]
                mean = self._sequence(self.actor, batch, ids)
                lp = log_prob(batch.raw_actions[k:, ids][mask], mean[mask], self.actor.log_std)
                log_ratio = lp - batch.old_log_prob[k:, ids][mask]
                ratio = log_ratio.exp()
                surrogate = torch.minimum(ratio * advantages[:, ids][mask],
                    ratio.clamp(1-cfg.clip, 1+cfg.clip) * advantages[:, ids][mask])
                actor_loss = -ACTION_DIM * surrogate.mean()
                self.actor_opt.zero_grad(set_to_none=True)
                actor_loss.backward()
                actor_grad = nn.utils.clip_grad_norm_(self.actor.parameters(), cfg.max_grad_norm)
                self.actor_opt.step()
                value = self._sequence(self.critic, batch, ids).squeeze(-1)[mask]
                old = old_values[:, ids][mask]
                clipped = old + (value - old).clamp(-cfg.clip, cfg.clip)
                raw_loss = F.huber_loss(value, targets[:, ids][mask], delta=cfg.huber_delta, reduction="none")
                clipped_loss = F.huber_loss(clipped, targets[:, ids][mask], delta=cfg.huber_delta, reduction="none")
                critic_loss = torch.maximum(raw_loss, clipped_loss).mean()
                self.critic_opt.zero_grad(set_to_none=True)
                critic_loss.backward()
                critic_grad = nn.utils.clip_grad_norm_(self.critic.parameters(), cfg.max_grad_norm)
                self.critic_opt.step()
                metrics.append(torch.stack((actor_loss.detach(), critic_loss.detach(), actor_grad, critic_grad,
                                            (ratio-1-log_ratio).detach().mean())))
        self.tensor_updates += 1
        result = torch.stack(metrics).mean(0)
        if not torch.isfinite(result).all():
            raise FloatingPointError("Nonfinite recurrent PPO tensor update")
        return result

