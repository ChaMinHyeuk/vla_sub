import torch
import torch.nn as nn


class ActorMLP(nn.Module):
    """rsl_rl actor: MLP with ELU activations."""
    def __init__(self, obs_dim: int, act_dim: int, hidden: list[int]):
        super().__init__()
        layers = []
        prev = obs_dim
        for h in hidden:
            layers.append(nn.Linear(prev, h))
            layers.append(nn.ELU())
            prev = h
        layers.append(nn.Linear(prev, act_dim))
        self.mlp = nn.Sequential(*layers)

    def forward(self, x):
        return self.mlp(x)


class PolicyRunner:
    def __init__(self, path: str, device: str = "auto"):
        if device == "auto":
            device = "cuda:0" if torch.cuda.is_available() else "cpu"
        self.device = torch.device(device)

        # TorchScript (.jit) vs state_dict checkpoint 자동 감지
        try:
            self.model = torch.jit.load(path, map_location=self.device).eval()
        except RuntimeError:
            ckpt = torch.load(path, map_location=self.device, weights_only=False)
            sd = ckpt["actor_state_dict"]
            # state_dict에서 구조 추론
            obs_dim = sd["mlp.0.weight"].shape[1]
            act_dim = sd["mlp.6.weight"].shape[0]
            hidden = [sd[f"mlp.{i}.weight"].shape[0]
                      for i in range(0, 7, 2) if f"mlp.{i}.weight" in sd][:-1]
            self.model = ActorMLP(obs_dim, act_dim, hidden).to(self.device)
            # distribution.std_param 등 actor 전용이 아닌 키 필터링
            filtered = {k: v for k, v in sd.items() if k.startswith("mlp.")}
            self.model.load_state_dict(filtered)
            self.model.eval()
            print(f"[Policy] Loaded state_dict checkpoint: obs={obs_dim} -> {hidden} -> act={act_dim}")

    def infer(self, obs_np):
        with torch.no_grad():
            t = torch.tensor(obs_np, dtype=torch.float32, device=self.device).unsqueeze(0)
            out = self.model(t).squeeze(0).cpu().numpy()
        return out
