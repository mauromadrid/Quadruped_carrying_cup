"""python export.py runs/NAME.pt OUT.mat : weights for rlLegs.m, plus 50 test inputs and outputs."""
import sys, torch, numpy as np
from scipy.io import savemat
from ppo_net import AC
c = torch.load(sys.argv[1], weights_only=False); f = AC(96, 12); f.load_state_dict(c['f']); w = f.state_dict(); d = {}
for k, i in enumerate((0, 2, 4, 6)): d[f'W{k + 1}'] = w[f'pi.{i}.weight'].numpy(); d[f'b{k + 1}'] = w[f'pi.{i}.bias'].numpy()
o = torch.randn(50, 96) * .5; d['o_test'] = o.numpy(); d['a_test'] = f.pi(o).detach().numpy(); d['it'] = c['it']; savemat(sys.argv[2], d); print('update', c['it'], sys.argv[2])
