from dataclasses import dataclass

import numpy as np

from .geometry import rotation, wrap_angle


@dataclass
class Edge:
    first: int
    second: int
    measurement: np.ndarray
    information: np.ndarray
    kind: str


def residual_jacobians(first, second, measurement):
    ri, rz = rotation(first[2]).T, rotation(measurement[2]).T
    local_delta = ri @ (second[:2] - first[:2])
    error = np.r_[rz @ (local_delta - measurement[:2]),
                  wrap_angle(second[2] - first[2] - measurement[2])]
    a, b = np.zeros((3, 3)), np.zeros((3, 3))
    a[:2, :2] = -rz @ ri
    a[:2, 2] = rz @ np.array([local_delta[1], -local_delta[0]])
    b[:2, :2] = rz @ ri
    a[2, 2], b[2, 2] = -1, 1
    return error, a, b


class PoseGraph:
    def __init__(self):
        self.poses = []
        self.edges = []

    def add_edge(self, first, second, measurement, sigma, kind, information=None):
        self.edges.append(Edge(first, second, np.array(measurement),
                               np.diag(1 / np.asarray(sigma) ** 2) if information is None else
                               np.asarray(information,dtype=float), kind))

    def cost(self, poses=None):
        """Evaluate the same Huber objective without assembling a new system."""
        poses = self.poses if poses is None else poses
        cost = 0.0
        for edge in self.edges:
            first, second = poses[edge.first], poses[edge.second]
            ri, rz = rotation(first[2]).T, rotation(edge.measurement[2]).T
            local_delta = ri @ (second[:2] - first[:2])
            error = np.r_[rz @ (local_delta - edge.measurement[:2]),
                          wrap_angle(second[2] - first[2] - edge.measurement[2])]
            norm = float(np.sqrt(max(0, error @ edge.information @ error)))
            delta = 3.0
            cost += norm ** 2 if norm <= delta else 2 * delta * norm - delta ** 2
        return cost

    def linearise(self, poses=None, sparse=False):
        """Fix pose zero to remove the graph's unconstrained global translation and rotation."""
        poses = self.poses if poses is None else poses
        size = 3 * (len(poses) - 1)
        h, gradient, cost = ({} if sparse else np.zeros((size, size))), np.zeros(size), 0.0
        for edge in self.edges:
            error, a, b = residual_jacobians(poses[edge.first], poses[edge.second], edge.measurement)
            norm = float(np.sqrt(max(0, error @ edge.information @ error)))
            # Huber loss limits the influence of inconsistent constraints.
            delta = 3.0
            weight = min(1.0, delta / max(norm, 1e-12))
            info = weight * edge.information
            cost += norm ** 2 if norm <= delta else 2 * delta * norm - delta ** 2
            blocks = [(node, jac) for node, jac in ((edge.first, a), (edge.second, b)) if node]
            for node, jac in blocks:
                rows = slice(3 * (node - 1), 3 * node)
                gradient[rows] += jac.T @ info @ error
                for other, other_jac in blocks:
                    cols = slice(3 * (other - 1), 3 * other)
                    block = jac.T @ info @ other_jac
                    if sparse:
                        key = (node-1, other-1)
                        h[key] = h.get(key, np.zeros((3,3))) + block
                    else:
                        h[rows, cols] += block
        if sparse:
            from scipy.sparse import coo_matrix
            rr,cc,values = [],[],[]
            for (i,j),block in h.items():
                for a in range(3):
                    for b in range(3):
                        rr.append(3*i+a); cc.append(3*j+b); values.append(block[a,b])
            h = coo_matrix((values,(rr,cc)),shape=(size,size)).tocsc()
        return h, gradient, cost

    def optimise(self, iterations=15):
        if len(self.poses) < 2:
            return
        for _ in range(iterations):
            sparse = len(self.poses) > 200
            h, gradient, cost = self.linearise(sparse=sparse)
            accepted = False
            for damping in (1e-6, 1e-4, 1e-2, 1.0):
                if sparse:
                    from scipy.sparse import diags
                    from scipy.sparse.linalg import spsolve
                    step = spsolve(h + damping * diags(np.maximum(h.diagonal(),1)), -gradient)
                else:
                    step = np.linalg.solve(h + damping * np.diag(np.maximum(np.diag(h), 1)), -gradient)
                trial = [self.poses[0].copy()]
                for i, pose in enumerate(self.poses[1:]):
                    moved = pose + step[3 * i:3 * i + 3]
                    moved[2] = wrap_angle(moved[2])
                    trial.append(moved)
                if self.cost(trial) <= cost + 1e-10:
                    self.poses = trial
                    accepted = True
                    break
            if not accepted or np.max(np.abs(step)) < 1e-5:
                break

    def last_covariance(self):
        if len(self.poses) < 2:
            return np.zeros((3, 3))
        sparse = len(self.poses) > 200
        h, _, _ = self.linearise(sparse=sparse)
        rhs = np.zeros((h.shape[0], 3))
        rhs[-3:] = np.eye(3)
        if sparse:
            from scipy.sparse.linalg import spsolve
            covariance = spsolve(h,rhs)[-3:]
        else:
            covariance = np.linalg.solve(h, rhs)[-3:]
        return (covariance + covariance.T) / 2
