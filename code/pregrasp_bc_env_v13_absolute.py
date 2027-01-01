from __future__ import annotations
import numpy as np
from pregrasp_bc_env_v11 import SO101PregraspBCEnvV11

class SO101PregraspBCEnvV13Absolute(SO101PregraspBCEnvV11):
    """V11/V12 observation and physics, with absolute encoded arm targets."""
    def encode_arm_targets(self,targets):
        targets=np.asarray(targets,dtype=np.float64)
        encoded=2.0*(targets-self.ctrl_low[:5])/(self.ctrl_high[:5]-self.ctrl_low[:5])-1.0
        candidates=np.stack([np.nextafter(encoded,-np.inf),encoded,np.nextafter(encoded,np.inf)])
        decoded=self.ctrl_low[:5]+(candidates+1.0)*.5*(self.ctrl_high[:5]-self.ctrl_low[:5])
        return np.take_along_axis(candidates,np.argmin(np.abs(decoded-targets),axis=0)[None,:],axis=0)[0]
    def decode_arm_action(self,action):
        action=np.clip(np.asarray(action,dtype=np.float64),-1.0,1.0)
        return np.clip(self.ctrl_low[:5]+(action+1.0)*.5*(self.ctrl_high[:5]-self.ctrl_low[:5]),self.ctrl_low[:5],self.ctrl_high[:5])
    def reset(self,seed=None,options=None):
        # The inherited reset uses an all-zero delta action while the open
        # gripper settles.  In absolute mode zero means the control-range
        # midpoint, so explicitly hold the initialized arm target instead.
        self._reset_hold_arm=True
        try:return super().reset(seed=seed,options=options)
        finally:self._reset_hold_arm=False
    def _apply_action(self,action):
        action=np.clip(np.asarray(action,dtype=np.float64),-1.0,1.0)
        desired=self.targets[:5].copy() if getattr(self,"_reset_hold_arm",False) else self.decode_arm_action(action[:5])
        target_error=desired-self.targets[:5]
        limited=self.targets[:5]+np.clip(target_error,-self.delta_scale[:5],self.delta_scale[:5])
        self.targets[:5]=np.where(np.abs(target_error)<=self.delta_scale[:5],desired,limited)
        self.targets[:5]=np.clip(self.targets[:5],self.ctrl_low[:5],self.ctrl_high[:5])
        if action[5]<=-self.GRIPPER_COMMAND_THRESHOLD:self.gripper_command="CLOSE"
        elif action[5]>=self.GRIPPER_COMMAND_THRESHOLD:self.gripper_command="OPEN"
        gripper_desired=self.GRIPPER_CLOSED if self.gripper_command=="CLOSE" else self.GRIPPER_OPEN
        self.targets[5]+=np.clip(gripper_desired-self.targets[5],-self.MAX_GRIPPER_DELTA,self.MAX_GRIPPER_DELTA)
        self.targets[5]=np.clip(self.targets[5],self.ctrl_low[5],self.ctrl_high[5]);self.data.ctrl[self.actuator_ids]=self.targets
        import mujoco
        for _ in range(self.frame_skip):mujoco.mj_step(self.model,self.data)
