"""Batched collision-free rigid-body surrogate for bounded contact search.

Qualification always requires native replay. This model advances COM motion,
body rates and motor lag. It introduces no independent tangential force.
"""
from __future__ import annotations
import numpy as np
from .contact_environment import PlatformSpec, _euler_xyz
from .flight import allocate_ctbr, load_profile
from .flight_suite import rotation_matrix


class ContactSearchModel:
    def __init__(self, recipe, integration_dt_s=.0025):
        self.profile = load_profile()
        self.platform = PlatformSpec.m2_inclined_27p5()
        self.recipe = recipe.to_episode_recipe(self.platform)
        self.dt = integration_dt_s
        self.substeps = round(.005 / self.dt)
        if self.substeps < 1 or not np.isclose(self.substeps*self.dt,.005):
            raise ValueError("Integration dt must divide the control interval")
        self.reference = np.array([0.,0.,-.01986282])
        self.gravity = self.platform.rotation.T @ np.array([0.,0.,-self.profile.gravity_m_s2])
        self.inverse_inertia = np.linalg.inv(self.profile.inertia_kg_m2)

    def initial(self, n):
        r = rotation_matrix(_euler_xyz(self.recipe.attitude_error_deg))
        contact = np.r_[self.recipe.tangent_offset_m,self.recipe.standoff_m]
        pos = np.tile(contact-r@self.reference,(n,1))
        vel = np.tile(np.r_[self.recipe.tangent_velocity_m_s,-self.recipe.inward_speed_m_s],(n,1))
        return (pos,vel,np.tile(r,(n,1,1)),np.tile(self.recipe.body_rate_rad_s,(n,1)),
                np.tile(self.profile.hover_motor_thrust_N,(n,1)))

    def integrate(self, pos, vel, rotation, rates, motors, targets):
        wrench = motors @ self.profile.mixer.T
        accel = self.gravity + rotation[:,:,2]*(wrench[:,:1]/self.profile.mass_kg)
        alpha = (wrench[:,1:] - np.cross(rates,rates@self.profile.inertia_kg_m2.T))@self.inverse_inertia.T
        # Explicit force/rate evaluation, semi-implicit position, exponential rotation.
        rv=rates*self.dt
        angle=np.linalg.norm(rv,axis=1)
        skew=np.zeros((len(pos),3,3))
        skew[:,0,1]=-rv[:,2];skew[:,0,2]=rv[:,1]
        skew[:,1,0]=rv[:,2];skew[:,1,2]=-rv[:,0]
        skew[:,2,0]=-rv[:,1];skew[:,2,1]=rv[:,0]
        a=np.sinc(angle/np.pi)[:,None,None]
        b=(.5*np.sinc(angle/(2*np.pi))**2)[:,None,None]
        rotation[:] = rotation @ (np.eye(3)+a*skew+b*(skew@skew))
        rates += self.dt*alpha
        vel += self.dt*accel
        pos += self.dt*vel
        motors += -np.expm1(-self.dt/self.profile.motor_time_constant_s)*(targets-motors)

    def evaluate(self, vectors, return_history=False):
        x=np.asarray(vectors,dtype=float)
        if x.ndim==1:x=x[None,:]
        n=len(x)
        pos,vel,rotation,rates,motors=self.initial(n)
        score=np.full(n,1.e6)
        done=np.zeros(n,dtype=bool)
        best_distance=np.full(n,np.inf)
        history=[]
        for step in range(600):
            phase=min(step//100,5)
            refs=x[:,phase*4:phase*4+4]
            # R.T @ cross(R.z, z) == cross(body_z, R.T @ z).
            error=np.cross(np.broadcast_to([0.,0.,1.],(n,3)),rotation[:,2,:])
            target_rate=refs[:,:3]+3*error-.8*rates
            factor=refs[:,3].copy()
            if phase>=4:
                target_rate-=1.2*rates+1.5*pos*[1.,1.,0.]
                factor+=.08*np.clip(.20+vel[:,2],-.5,.5)
            command=np.column_stack((np.clip(factor,.2,2.5)*self.profile.hover_thrust_N,
                                     np.clip(target_rate,-6,6)))
            targets,_=allocate_ctbr(self.profile,command,rates,rate_limit_override_rad_s=6.)
            if return_history:
                history.append(dict(t_s=step*.005,position=pos[0].tolist(),velocity=vel[0].tolist(),
                                    rotation=rotation[0].tolist(),rates=rates[0].tolist(),motors=motors[0].tolist(),
                                    command=command[0].tolist()))
            for _ in range(self.substeps):
                point=pos+np.einsum('nij,j->ni',rotation,self.reference)
                point_velocity=vel+np.einsum('nij,nj->ni',rotation,np.cross(rates,self.reference))
                sn=-point_velocity[:,2]
                vt=np.linalg.norm(point_velocity[:,:2],axis=1)
                angle=np.rad2deg(np.arccos(np.clip(rotation[:,2,2],-1,1)))
                omega=np.linalg.norm(rates,axis=1)
                best_distance=np.minimum(best_distance,np.linalg.norm(point,axis=1))
                self.integrate(pos,vel,rotation,rates,motors,targets)
                after=pos+np.einsum('nij,j->ni',rotation,self.reference)
                crossed=(point[:,2]>0)&(after[:,2]<=0)&~done
                fraction=np.divide(point[:,2],point[:,2]-after[:,2],
                                   out=np.zeros(n),where=(point[:,2]-after[:,2])!=0)
                hit=point+fraction[:,None]*(after-point)
                outside=np.maximum(np.abs(hit[:,:2])/[.15,.11]-1,0)
                violations=np.column_stack((outside,np.maximum(.02-sn,0)/.33,
                         np.maximum(sn-.35,0)/.33,np.maximum(vt-.25,0)/.25,
                         np.maximum(angle-8,0)/8,np.maximum(omega-1.5,0)/1.5))
                cost=(violations**2).sum(axis=1)
                margin=.001*((hit[:,:2]/[.15,.11])**2).sum(axis=1)+.001*(vt/.25)**2
                score[crossed]=(cost+margin)[crossed]
                done|=crossed
            if done.all() and not return_history: break
        score[~done]=100+100*best_distance[~done]**2
        return (score,history) if return_history else score
