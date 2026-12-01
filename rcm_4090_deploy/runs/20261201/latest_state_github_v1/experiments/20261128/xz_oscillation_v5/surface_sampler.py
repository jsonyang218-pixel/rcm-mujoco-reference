"""Training-only stratified sampler for teacher trajectories, with no held-out ids."""
import torch

def build_pools(metadata,train_ids,validation_ids):
 train=list(map(int,train_ids));validation=set(map(int,validation_ids));assert train and len(train)==len(set(train)) and set(train).isdisjoint(validation)
 pools={}
 for i in train:
  m=metadata[i];assert m['split']=='train' and m['target'] in ('E40','E42');kind=m['input_class'];assert kind in ('approaching','receding','settled');pools.setdefault(kind,{}).setdefault(m['target'],{}).setdefault(m['episode'],[]).append(i)
 assert len(pools)>=2 and 'settled' in pools, 'need holding and at least one moving class'
 return pools

def draw(pools,generator,size):
 def choice(values):return values[int(torch.randint(len(values),(1,),generator=generator))]
 out=[]
 for _ in range(size):
  kind=choice(sorted(pools));target=choice(sorted(pools[kind]));episode=choice(sorted(pools[kind][target]));out.append(choice(pools[kind][target][episode]))
 return out

def counts(pools):
 return {kind:sum(len(ids) for episodes in targets.values() for ids in episodes.values()) for kind,targets in pools.items()}
