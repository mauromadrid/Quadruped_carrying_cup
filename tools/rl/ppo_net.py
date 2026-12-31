import torch, torch.nn as nn
def net(o, out): return nn.Sequential(nn.Linear(o, 256), nn.ELU(), nn.Linear(256, 128), nn.ELU(), nn.Linear(128, 64), nn.ELU(), nn.Linear(64, out))
class AC(nn.Module):
    def __init__(s, o, a):
        super().__init__(); s.pi = net(o, a); s.v = net(o, 1); s.ls = nn.Parameter(torch.zeros(a)); s.pi[-1].weight.data *= .01
    def dist(s, o): return torch.distributions.Normal(s.pi(o), s.ls.clamp(-2.5, .5).exp())
