"""Static, zero-drive-effort hanging configurations for offline mounted review."""
import numpy as np
from scipy.optimize import minimize


def find_static_hang(geometry, scenario, seeds):
    """Minimize gravitational potential; reject contacts and artificial bound support.

    Optimization iterates are not a physical path or release simulation. An
    accepted endpoint has exact D3 closure, 2 mm clearance, zero initial velocity,
    small gravity torque and a locally nonnegative potential-energy Hessian.
    """
    from controls.controller.limits import reduced_dynamics
    g=geometry
    saved_q=g.seed.copy()
    bounds=np.radians([g.mapping.raw_limits(i) for i in range(1,7)])
    bounds[:,0]+=1e-5;bounds[:,1]-=1e-5
    bodies=np.array(sorted(g.arm_bodies))
    gravity=np.asarray(scenario['gravity_surface_frame_m_s2'])
    g.model.opt.gravity[:]=gravity
    attempts=[]

    def energy(raw_rad):
        g.data.qpos[:]=saved_q;g.closure.last=saved_q.copy()
        g._set_pose(np.degrees(raw_rad));g.mj.mj_comPos(g.model,g.data)
        return -float(g.model.body_mass[bodies] @ (g.data.xipos[bodies] @ gravity))

    def bounded_energy(raw_rad):
        try: return energy(raw_rad)
        except ValueError: return 1e6

    for seed in seeds:
        fit=minimize(bounded_energy,np.clip(np.radians(seed),*bounds.T),method='L-BFGS-B',
                     bounds=bounds,options=dict(maxiter=350,ftol=1e-13,gtol=1e-7))
        raw=np.degrees(fit.x)
        try:
            g.check(raw,clearance_mm=2.)
            _,bias=reduced_dynamics(g,raw,pose_check=g._set_pose)
            if max(abs(bias)) > .001:
                raise ValueError(f'Not freely balanced: max gravity torque {max(abs(bias)):.6f} Nm')
            h=1e-4;H=np.zeros((6,6));E=energy(fit.x)
            for i in range(6):
                ei=np.eye(6)[i]*h
                H[i,i]=(energy(fit.x+ei)-2*E+energy(fit.x-ei))/h**2
                for j in range(i):
                    ej=np.eye(6)[j]*h
                    H[i,j]=H[j,i]=(energy(fit.x+ei+ej)-energy(fit.x+ei-ej)-energy(fit.x-ei+ej)+energy(fit.x-ei-ej))/(4*h*h)
            eigen=np.linalg.eigvalsh(H)
            if eigen.min() < -1e-4: raise ValueError('Gravity equilibrium is locally unstable')
            g.check(raw,clearance_mm=2.)
            gap=np.linalg.norm(g.data.site_xpos[g.closure.sites[0]]-g.data.site_xpos[g.closure.sites[1]])
            result=dict(scenario,status='static_hang_checked',raw_deg=raw.tolist(),
                        model_deg=[g.mapping.model(i,q) for i,q in enumerate(raw,1)],
                        gravity_torque_nm=bias.tolist(),max_gravity_torque_nm=float(max(abs(bias))),
                        initial_velocity_deg_s=[0.]*6,actuator_effort_nm=[0.]*6,
                        minimum_steel_clearance_mm=g.surface_clearance()[0],
                        energy_hessian_eigenvalues=eigen.tolist(),d3_gap_mm=float(gap*1000),
                        solver_success=bool(fit.success),potential_energy_j=float(E),
                        basis='Local gravitational potential minimum; static boundary condition, not release playback',
                        attempts=attempts)
            print(scenario['name']+': static hang checked',flush=True)
            return result
        except ValueError as exc:
            attempts.append(dict(reason=str(exc),model_deg=[g.mapping.model(i,q) for i,q in enumerate(raw,1)]))
    print(scenario['name']+': static hang unresolved',flush=True)
    return dict(scenario,status='static_hang_unresolved',reason=attempts[-1]['reason'],attempts=attempts,
                basis='No clear free equilibrium found by bounded local search; contact-supported rest requires a separate model')
