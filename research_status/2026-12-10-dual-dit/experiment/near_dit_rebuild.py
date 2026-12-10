import math
import torch
from torch import nn

class Block(nn.Module):
    def __init__(self,n):
        super().__init__()
        self.l1=nn.LayerNorm(n,elementwise_affine=False)
        self.l2=nn.LayerNorm(n,elementwise_affine=False)
        self.mod=nn.Sequential(nn.SiLU(),nn.Linear(n,6*n))
        nn.init.zeros_(self.mod[-1].weight);nn.init.zeros_(self.mod[-1].bias)
        self.att=nn.MultiheadAttention(n,4,batch_first=True)
        self.ff=nn.Sequential(nn.Linear(n,3*n),nn.GELU(),nn.Linear(3*n,n))
    def forward(self,x,c):
        a,b,g,d,e,h=self.mod(c).unsqueeze(1).chunk(6,-1)
        y=self.l1(x)*(1+b)+a
        x=x+(1+g)*self.att(y,y,y,need_weights=False)[0]
        return x+(1+h)*self.ff(self.l2(x)*(1+e)+d)

class NearDiT(nn.Module):
    def __init__(self,n=128):
        super().__init__()
        self.obs=nn.Sequential(nn.Linear(17,n),nn.SiLU(),nn.Linear(n,n))
        self.time=nn.Sequential(nn.Linear(32,n),nn.SiLU(),nn.Linear(n,n))
        self.action=nn.Linear(3,n)
        self.pos=nn.Parameter(torch.randn(1,16,n)*.02)
        self.blocks=nn.ModuleList([Block(n) for _ in range(4)])
        self.out=nn.Sequential(nn.LayerNorm(n),nn.Linear(n,3))
        self.stop=nn.Sequential(nn.LayerNorm(n),nn.Linear(n,3))
        self.register_buffer("freq",torch.exp(torch.arange(16)*(-math.log(10000)/15)))
        self.register_buffer("scale",torch.tensor([.002,.002,.001]))
    def forward(self,obs,x,t):
        freq=1000*t[:,None]*self.freq
        c=self.obs(obs)+self.time(torch.cat([freq.sin(),freq.cos()],-1))
        h=self.action(x)+self.pos
        for b in self.blocks:h=b(h,c)
        return self.out(h),self.stop(h)
    @torch.no_grad()
    def decode(self,obs,z):
        x=z
        for k in range(4):
            vel,logit=self(obs,x,torch.full((len(x),),k/4,device=x.device))
            x=x+vel*.25
        _,logit=self(obs,x,torch.ones(len(x),device=x.device))
        return torch.where(logit>0,torch.zeros_like(x),x*self.scale)
