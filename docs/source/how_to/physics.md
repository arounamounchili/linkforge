# Configuring Physics & Inertia

LinkForge provides tools to configure stable and accurate physics simulations matching real-world counterparts.

## Automatic Inertia Calculation

By default, LinkForge calculates the mass properties (Inertia Tensor and Center of Mass) automatically based on the geometry of your link.

1. Select your Link object.
2. Go to the **LinkForge Panel** > **Physics Settings**.
3. Ensure **Auto-Calculate Inertia** is **CHECKED**.
4. Set the **Mass** (kg).

The inertia tensor and Center of Gravity (CoG) are computed from all collision geometries on the link (falling back to all visual geometries if no collisions exist). Primitives (`Box`, `Cylinder`, `Sphere`) use exact analytic formulas, while closed meshes in Blender use exact polyhedral (Mirtich) integration. Multi-part links are combined using volume-weighted CoG and the parallel-axis theorem.

:::{important}
Multi-geometry combination assumes **uniform density** and **non-overlapping** collision volumes (overlapping regions are counted per part). Open or non-manifold meshes fall back to a bounding-box approximation with a warning.
:::

:::{note}
**Importing Robots**: When importing an existing URDF/XACRO, LinkForge disables **Auto-Calculate Inertia** by default. This ensures that the original inertia tensors from your existing file are preserved and not overwritten by Blender's approximations.
:::

## Manual Center of Mass (Inertial Origin)

Sometimes, the geometric center is not the physical center of mass (e.g., a battery pack inside a chassis). You can manually offset the Center of Mass (COM).

1. **Uncheck** "Auto-Calculate Inertia" (the manual fields are automatically pre-filled with the computed tensor and CoG so you can tweak them directly).
2. You will see new fields for **Inertial Origin**:
   - **Pos**: XYZ offset from the link origin.
   - **Rot**: RPY rotation of the inertia frame (radians, **XYZ order**).

### Visualizing the Center of Mass
When inspecting or configuring mass distributions:
- **Hidden by Default**: In LinkForge 1.5.3+, inertia gizmos are hidden by default to keep your 3D viewport clean.
- **Quick Toggle**: Click the **Inertia** button in the **Forge > Viewport Overlays** toolbar (or enable **Show Inertia Gizmos** in Preferences) to display the Center of Mass and principal inertia boxes.
- **Progressive Disclosure**: By default, inertia visualizations are filtered to the **Selected Link Only**, preventing dozens of inertia boxes from overlapping in large assemblies. You can switch to **All Links** in **Preferences > Inertia Visualization > Display Mode**.
- **Visual Appearance**: A **Yellow Wireframe Box/Sphere** (Center of Mass) with **Orange/White Axes** represents the **Principal Axes of Inertia** and the exact physical center of the object.
- Moving the **Pos** values will shift this visualization relative to the link origin in real time.

### Example: Lowering the COM
To make a mobile robot more stable, you often want the center of mass to be low.
1. Uncheck **Auto-Calculate**.
2. Set **Inertial Origin Z** to a negative value (e.g., `-0.05`).
3. You will see the inertia visualization box shift downwards.

## Troubleshooting Physics

### "Exploding" Robot in Gazebo
If your robot explodes or flies away immediately upon spawning:

1. **Check for Negative/Zero Inertia**: Run the LinkForge **Validator**. It will catch zero-mass links or invalid tensors. LinkForge enforces the **Triangle Inequality** for principal moments to ensure every tensor is physically plausible.
2. **Check Collisions**: Ensure adjacent links have collisions that don't overlap in the "Zero Configuration". LinkForge automatically displays generated collision meshes in "X-Ray" mode (Visible In Front) to help you inspect internal overlaps.
3. **Inertia Too Small**: Very small inertia values (like `1e-9`) can cause numerical instability in physics engines. Try increasing the mass or size slightly if possible, or bundle small parts into a larger parent link.

---

## Programmatic Usage

When building robots with the `RobotBuilder` Composer, inertia is calculated
automatically when you call `.mass()` on the `LinkBuilder`. This is the
Python equivalent of enabling **Auto-Calculate Inertia** in Blender.

```python
from linkforge.core import box, RobotBuilder

builder = RobotBuilder("my_robot")

# Defining chassis with a visual box, an inferred collision box, and 5.0 kg mass
# This will automatically compute the physical inertia tensor
builder.link("chassis") \
    .visual(box(1.0, 0.8, 0.3)) \
    .collision() \
    .mass(5.0) \
    .root()
```

::: {important}
**Hardened Physics**: LinkForge has been upgraded with
production-grade numerical hardening. The mesh inertia pipeline now uses the
**Mirtich algorithm** (Divergence Theorem) combined with:
- **Numerical Conditioning**: Automatically translates meshes to a local origin
  during integration to preserve floating-point precision on large assets.
- **Physicality Audits**: Uses **Sylvester’s Criterion** to ensure every
  calculated tensor is physically possible (Positive Semi-Definite).
- **Topology Linting**: A 5-phase validation pass catches "unwelded" vertices
  and inconsistent winding *before* calculations begin.
:::
