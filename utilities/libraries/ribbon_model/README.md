# Ribbon Model: 3D Track and Raceline Representation

$s \in [0, L)$: **arc length** in m along the reference line from a chosen point. $L$ is the total length of the reference line. For a closed track, we have $s = L \iff s = 0$.

At every $s$, we attach three unit vectors, defining a **road frame**: $$R(s) = \begin{bmatrix} t(s) & l(s) & u(s) \end{bmatrix},$$where $t(s)$ is the **tangent** along the road, $l(s)$ the **lateral** vector (points to the left), and $u(s)$ is the **road normal** (points up, out of the road surface). $R(s)$ becomes the orientation of the road at $s$ relative to the world frame.

If $X$, $Y$, $Z$ ($Z$ pointing up) define the world frame axes, $R(s)$ can be described as an application of yaw then pitch then roll Euler angles: $$R(s) = R_Z (\theta (s)) \ R_Y(\mu(s)) \ R_X(\phi(s)),$$where $\theta(s)$ is the **yaw / heading**, $\mu(s)$ is the **pitch / slope** and $\phi(s)$ is the **roll / banking** and where $R_{\{X, Y, Z\}}$ are the elementary rotations around the respective axes.  In other words, the road frame is a *rotation of the world frame*.

Let $C(s) \in \mathbb{R}^3$ be the **3D world position of the centerline at arc length $s$**. $C(s)$ is not stored independently, but computed from the angles (once, then cached). Let the tangent at $s$ be: $$t(s) = R(s) e_x = R(s) \begin{bmatrix} 1 \\ 0 \\0\end{bmatrix} = R_Z (\theta (s)) \ R_Y(\mu(s)) \ R_X(\phi(s)) \begin{bmatrix} 1 \\ 0 \\0\end{bmatrix} = \begin{bmatrix} \cos \theta(s) \cos \mu (s) \\ \sin \theta (s) \cos \mu(s) \\ - \sin \mu (s) \end{bmatrix}.$$Note the $-\sin \mu$: a positive pitch $\mu$ means the road goes **downhill**. Moving a small distance $\Delta s$ along the road (along $t(s)$) changes our position as: $$C(s + \Delta s) \approx C(s) + t(s) \Delta s.$$ After $k+1$ steps, we are hence at $C_{k+1} = C_k + t_k \Delta s$, where $t_k$ is the tangent at that step. Letting $\Delta s \rightarrow 0$, and given an initial position $C(0)$ (e.g. start of the centerline), this then becomes an integral: $$C(s) = C(0) + \int_0^s t(\sigma) d\sigma.$$Per component, it boils down to: $$C_X(s) = C_X(0) + \int_0^s \cos \theta (\sigma) \cos \mu (\sigma)\  d \sigma, \ C_Y(s) = C_Y(0) + \int_0^s \sin \theta(\sigma) \cos \mu (\sigma) \ d \sigma, \ C_Z(s) = C_Z(0) + \int_0^s - \sin \mu(\sigma) \ d \sigma.$$In practice we can just compute it numerically as (trapezoid rule): $$C_{k+1} = C_k + \dfrac{1}{2}(t_k + t_{k+1} )\Delta s.$$
A point on the road surface is then described by $(s, d)$ (analogously to the Frenet coordinates): $$p(s, d) = C(s) + d \cdot  l (s),$$where $p(s, d)$ is the **3D world position of the surface point**, $d$ is the **lateral offset** in metres along the lateral vector $l$. $d$ is naturally bounded by the track boundaries: $$-d_{\text{right}}(s) \leq d \leq d_{\text{left}}(s).$$
In a 3 dimensional track, it becomes critical to keep track of how the road frame rotates. We describe as three **angular rates**: $$\Omega(s) = \begin{bmatrix} \Omega_x(s) \\ \Omega_y(s) \\ \Omega_z (s)\end{bmatrix}, \ \dfrac{dR}{ds} = R [\Omega]_\times \implies [\Omega]_\times = R^\top \dfrac{dR}{ds}$$We now compute the righthand side using the product rule: $$\dfrac{d}{ds} R_Z R_Y R_X = R_Z^\prime R_Y R_X + R_Z R_Y^\prime R_X + R_Z R_Y R_X^\prime.$$Let's now compute the derivative of a single rotation matrix: $$R_Z^\prime = \theta^\prime \begin{bmatrix}-s & -c  & 0 \\c & -s & 0 \\ 0 & 0 & 0 \end{bmatrix}.$$ We then multiply by the transpose (as needed by the RHS above), cancelling out the $\sin$ and $\cos$: $$R_Z^\top R_Z^\prime = \theta^\prime \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 0\end{bmatrix} = \theta^\prime [e_z]_\times.$$This method also applies for $Y$ and $X$. Hence, if we multiply the above by the transpose we get, using also the fact that rotation matrices are orthonormal : $$R_X^\top R_Y^\top R_Z^\top \ \dfrac{d}{ds}R_Z R_Y R_X = R_X^\top R_Y^\top \theta^\prime[e_z]_\times R_Y R_X+ R_X^\top \mu^\prime [e_y]_{\times} R_X+ \phi^\prime [e_x]_\times.$$As it holds that $A^\top [v]_\times A = [A^\top v]_\times$, the above simplifies to $$R_X^\top R_Y^\top R_Z^\top \ \dfrac{d}{ds}R_Z R_Y R_X = [(R_Y R_X)^\top e_z]_\times \theta^\prime + [R_X^\top e_y]_{\times}\mu^\prime + \phi^\prime [e_x]_\times.$$Finally, by linearity, and since $[v]_\times$ corresponds to exactly one $v$, we get the equation: $$\Omega = \phi^\prime e_x + \mu^\prime R_X^\top e_y + \theta^\prime (R_Y R_X)^\top e_z.$$ Plugging in the rotation matrices $R_X$ and $R_Y$ we finally obtain: $$\Omega_x = \phi^\prime - \theta^\prime \sin \mu, \ \Omega_y = \mu^\prime \cos \phi + \theta^\prime \cos \mu \sin \phi, \ \Omega_z = \theta^\prime \cos \mu \cos \phi - \mu^\prime \sin \phi.$$Their meaning:
- $\Omega_x$: the **banking rate**, how fast the road twists around its tangent $t$.
- $\Omega_y$: the **vertical curvature**, how fast the road bends over a crest ($\Omega_y > 0$) or into a dip ($\Omega_y < 0$).
- $\Omega_z$: the **in-plane curvature**, how fast the road turns left / right within its own surface (the 3D analogue of $\kappa$).

As they contain the derivatives of the angles, the angles must be smooth ($C^2$) for the rates (and their derivatives) to be smooth.

Given the position $P$ given by localisation, we need to project into $(s, d)$ by searching around the previous $s$ (to handle bridges and underpasses): $$(s, d) = \arg \min_{s, d} || P - p(s, d) ||.$$We define the **relative heading** $\chi$ as the angle between the car's forward direction and $t(s)$ in the road plane.

The raceline is then parametrised as: 
- $d^*(s)$, the lateral position of the raceline
- $\chi^*(s)$: the relative heading of the car along the raceline
- $v^*(s)$: the target speed
- ($a^*(s)$: the target longitudinal acceleration)

## Summary

The model has three layers: what is **stored**, what is **derived** from it, and how a **car is located** on it.

**Stored** (the source of truth):

| Stored                                        | Definition                                                                           |
| --------------------------------------------- | ------------------------------------------------------------------------------------ |
| $C(0)$                                        | Start point of the centerline (world frame)                                          |
| $L$                                           | Track length                                                                         |
| $\theta(s), \mu(s), \phi(s)$                  | Yaw (heading), pitch (slope) and roll (banking) of the road, as smooth $C^2$ splines |
| $d_{\text{left}}(s), d_{\text{right}}(s)$     | Track bounds: distance from the centerline to the left / right edge                  |
| Raceline: $d^*(s), \chi^*(s), v^*(s), a^*(s)$ | Lateral position, relative heading, target speed, target acceleration                |

**Derived** (computed from the stored quantities, once, then cached):

| Derived                                                   | From                                       | Meaning                                                                                  |
| --------------------------------------------------------- | ------------------------------------------ | ---------------------------------------------------------------------------------------- |
| $R(s) = [\, t \ \ l \ \ u \,]$                            | $\theta, \mu, \phi$                        | Road frame: forward, left, up                                                            |
| $C(s)$                                                    | integrating $t(s)$ from $C(0)$             | Centerline in world coordinates                                                          |
| $\Omega_x, \Omega_y, \Omega_z$                            | $\theta, \mu, \phi$ and their derivatives  | How fast the road twists (banking rate), bends over crests / dips, and turns in its own plane |
| $p(s, d) = C(s) + d \, l(s)$                              | $C, l$                                     | Any surface point in world coordinates                                                   |
| $p(s, d_{\text{left}}), \ p(s, -d_{\text{right}})$        | $C, l$, bounds                             | Track edges in world coordinates                                                         |
| $p(s, d^*)$, $R(s) R_Z(\chi^*)$                           | raceline                                   | Raceline position and car orientation in world coordinates                               |


