import numpy as np
from scipy.linalg import expm
# UR7e POE model from prevLabs/lab3 ur7e_flattened.urdf (all joints at zero, base frame)
W=np.array([[0,0,1],[0,1,0],[0,1,0],[0,1,0],[0,0,-1],[0,1,0]],float)
Q=np.array([[0,0,0.1625],[0,0,0.1625],[0.425,0,0.1625],[0.817,0.1333,0.1625],[0.817,0.1333,0.06285],[0.817,0.233,0.06285]],float)
def hat(w): return np.array([[0,-w[2],w[1]],[w[2],0,-w[0]],[-w[1],w[0],0]])
XI=[np.hstack([-np.cross(w,q),w]) for w,q in zip(W,Q)]
def twist_mat(xi):
    M=np.zeros((4,4));M[:3,:3]=hat(xi[3:]);M[:3,3]=xi[:3];return M
G0=np.eye(4);G0[:3,3]=[0.817,0.233,0.06285]
# tool0 orientation at zero: y-axis out of flange -> rotate so tool z = +y
G0[:3,:3]=np.array([[-1,0,0],[0,0,1],[0,1,0]],float)
def fk(q):
    g=np.eye(4)
    for xi,t in zip(XI,q): g=g@expm(twist_mat(xi)*t)
    return g@G0
def adj(g):
    R,p=g[:3,:3],g[:3,3];A=np.zeros((6,6));A[:3,:3]=R;A[3:,3:]=R;A[:3,3:]=hat(p)@R;return A
def jac_s(q):
    J=np.zeros((6,6));g=np.eye(4)
    for i,(xi,t) in enumerate(zip(XI,q)):
        J[:,i]=adj(g)@xi; g=g@expm(twist_mat(xi)*t)
    return J
