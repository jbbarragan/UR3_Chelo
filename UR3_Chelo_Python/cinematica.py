"""Milímetros/grados en RoboDK; radianes dentro de LM."""
import numpy as np
from scipy.spatial.transform import Rotation
from robodk.robomath import Mat


def mat(h):
    return Mat(np.asarray(h).tolist())


def array(h):
    return np.asarray(h.rows, dtype=float)


def quintico(u):
    u = np.clip(u, 0., 1.)
    return u**3 * (10 + u * (-15 + 6*u))


def dh(q):
    H = np.eye(4)
    for theta, a, d, alpha in zip(q, [0, -243.65, -213.25, 0, 0, 0],
            [151.9, 0, 0, 112.35, 85.35, 81.9], [np.pi/2, 0, 0, np.pi/2, -np.pi/2, 0]):
        c, s, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
        H = H @ np.array([[c, -s*ca, s*sa, a*c], [s, c*ca, -c*sa, a*s],
                         [0, sa, ca, d], [0, 0, 0, 1.]])
    return H


def disco(p, beta=75., azimut=0.):
    beta, azimut = np.deg2rad([beta, azimut])
    normal = np.array([0., -1., 0.])
    tangent = np.array([np.cos(azimut), 0, np.sin(azimut)])
    ex = np.sin(beta)*normal + np.cos(beta)*tangent
    ez = np.cos(beta)*normal - np.sin(beta)*tangent
    R = np.column_stack([ex, np.cross(ez, ex), ez])
    D = np.diag([55.**2, 55.**2, 15.**2])
    n = R.T @ normal
    superficie = D @ n / np.sqrt(n @ D @ n)
    H = np.eye(4)
    H[:3, :3], H[:3, 3] = R, np.asarray(p) - R @ superficie
    return H


class Cinematica:
    def __init__(self, robot):
        self.robot = robot
        lo, hi, _ = robot.JointLimits()
        self.lo, self.hi = np.asarray(lo.list()).reshape(-1), np.asarray(hi.list()).reshape(-1)

    def fk(self, q_rad):
        return array(self.robot.SolveFK(np.rad2deg(q_rad).tolist()))

    def residual(self, q, H):
        F = self.fk(q)
        ep = H[:3, 3] - F[:3, 3]
        er = Rotation.from_matrix(H[:3, :3] @ F[:3, :3].T).as_rotvec()
        return np.r_[ep/100., er], np.linalg.norm(ep), np.linalg.norm(er)

    def wrap(self, q, prev):
        q = np.asarray(q).reshape(-1)[:6]
        if len(q) != 6 or not np.isfinite(q).all():
            raise ValueError('Sin IK')
        low, high = np.ceil((self.lo-q)/360), np.floor((self.hi-q)/360)
        if np.any(low > high):
            raise ValueError('Fuera de límites articulares')
        return q + 360*np.clip(np.round((prev-q)/360), low, high)

    def solve(self, H, previous):
        q = self.wrap(self.robot.SolveIK(mat(H), previous.tolist()).list(), previous)
        q = self.refine(H, q)
        if np.max(np.abs(q-previous)) >= 12:
            raise ValueError('Discontinuidad articular >=12 grados')
        return q

    def refine(self, H, seed):
        # Semilla nativa primero: evita cientos de FK remotas por muestra.
        q = np.deg2rad(seed); damping = 1e-3; step_fd = 1e-5
        for _ in range(4):
            e, ep, er = self.residual(q, H)
            if ep <= .001 and er <= 1e-6:
                return np.rad2deg(q)
            J = np.column_stack([(self.residual(q + np.eye(6)[j]*step_fd, H)[0] -
                  self.residual(q - np.eye(6)[j]*step_fd, H)[0])/(2*step_fd) for j in range(6)])
            A = J.T @ J; D = np.diag(np.maximum(np.diag(A), 1e-8))
            dq = -np.linalg.solve(A + damping*D, J.T @ e)
            dq *= min(1., np.deg2rad(5)/max(np.max(np.abs(dq)), 1e-15))
            trial = np.clip(q+dq, np.deg2rad(self.lo), np.deg2rad(self.hi))
            en = self.residual(trial, H)[0]
            if np.linalg.norm(en) < np.linalg.norm(e):
                q, damping = trial, max(1e-12, damping/3)
            else:
                damping *= 5
        _, ep, er = self.residual(q, H)
        if ep > .001 or er > 1e-6:
            raise ValueError('LM no converge')
        return np.rad2deg(q)

    def candidates(self, H, previous):
        Q = array(self.robot.SolveIK_All(mat(H)))
        result = []
        if Q.ndim == 2 and Q.shape[0] >= 6:
            for q in Q[:6].T:
                try:
                    q = self.refine(H, self.wrap(q, previous))
                    if not any(np.max(np.abs(q-r)) < 1e-5 for r in result):
                        result.append(q)
                except ValueError:
                    continue
        return sorted(result, key=lambda q: np.linalg.norm(q-previous))
