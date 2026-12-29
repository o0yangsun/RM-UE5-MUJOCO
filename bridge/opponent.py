"""Bounded sparring opponent for the practice lane, in MuJoCo coordinates."""
import math
import numpy as np


class Sparring:
    def __init__(self):
        self.next_plan=0.
        self.strafe=1
        self.reverse_at=0.
        self.command=(0.,0.)
        self.state="waiting"

    def move(self,game,d):
        bot=game.bot
        ref=game.referee
        if not ref.alive(1) or game.field.started is None:
            self.state="waiting"
            bot.drive(d,0.,0.,0.)
            return
        if d.time>=self.next_plan:
            self.next_plan=d.time+.08
            here=d.xpos[bot.base,:2]
            delta=here-d.xpos[game.player.base,:2]
            distance=float(np.linalg.norm(delta))
            normal=delta/max(.1,distance)
            if d.time>=self.reverse_at:
                self.strafe*=-1
                self.reverse_at=d.time+1.6
            retreat=(ref.hp[1]<.35*ref.max_hp[1] or ref.overheated[1] or ref.weak[1]
                     or bot.chassis.power.buffer<12 or not ref.alive(0))
            if retreat:
                self.state="recover"
                goal=np.array([8.,-2.45])
                if ref.hp[1]<.35*ref.max_hp[1]:
                    ref.order(1,d.time,heal=True)
            else:
                self.state="strafe" if distance<4.5 else "approach"
                tangent=np.array([-normal[1],normal[0]])
                goal=here+normal*(3.4-distance)+tangent*self.strafe*.65
            step=np.clip(goal,[5.8,-3.65],[8.2,-1.45])-here
            step*=min(1.5,.78/max(.001,np.linalg.norm(step)))
            yaw=bot._yaw(d.qpos[bot.q+3:bot.q+7])
            c,s=math.cos(yaw),math.sin(yaw)
            self.command=(c*step[0]+s*step[1],c*step[1]-s*step[0])
        bot.drive(d,*self.command,0.)

    def may_fire(self,ref):
        return self.state in ("strafe","approach") and ref.heat[1]<=200 and ref.can_fire(1)
