from __future__ import annotations
import torch
from torch import nn
class RecurrentImitationActor(nn.Module):
    def __init__(self,input_size=42,hidden_size=128,output_size=6):
        super().__init__();self.input=nn.Linear(input_size,128);self.lstm=nn.LSTM(128,hidden_size,1,batch_first=True);self.head=nn.Sequential(nn.Linear(hidden_size,128),nn.ReLU(),nn.Linear(128,output_size),nn.Tanh())
    def forward(self,x,state=None):
        x=torch.relu(self.input(x));y,state=self.lstm(x,state);return self.head(y),state
    def step(self,x,state=None):
        y,state=self.forward(x[:,None,:],state);return y[:,0,:],state
