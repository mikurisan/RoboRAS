"""一维任务、两个姿态、一个仿真旋钮。所有任务输出以毫米计。"""
import numpy as np
from core.manifold_core import s2r_orthogonal_equivalent_projection

# 两个真实误差 a、b 在近处贡献 a，在远处贡献 a + 2b。
full = [np.array([[1., 0.]]), np.array([[1., 2.]])]
effective = [np.array([[1.]]), np.array([[1.]])]
mean = np.array([1., 2.])
cov = np.array([[1., .25], [.25, 1.]])
for weights in ([1., 1.], [3., 1.]):
    fit = s2r_orthogonal_equivalent_projection(full, effective, mean, cov,
                                               weights=weights, reg_eps=0.)
    k = fit['K']
    residual = [(g - h @ k) @ mean for g, h in zip(full, effective)]
    print('权重', weights, 'K', k, '等效均值', fit['theta_eff_hat'],
          '方差', fit['Sigma_eff'][0, 0], '残差', np.ravel(residual))
    assert fit['orthogonality_fro_err'] < 1e-10
    assert fit['pythagorean_trace_err'] < 1e-10
