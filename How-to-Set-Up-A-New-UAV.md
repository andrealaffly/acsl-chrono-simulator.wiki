## 🛸 Platform Setup - Example Workflow

This example uses a quadrotor biplane designed at the Advanced Control Systems Lab (ACSL), Virginia Tech.

> [!NOTE]
> If you have not already installed the SolidWorks Plugin, please refer to [SolidWorks Plugin](SolidWorks-Plugin) for installation instructions, as the steps below assume it is already installed.

> [!TIP]
> Exported models can be imported into Chrono for simulation. However, color information from SolidWorks is not preserved in the `.obj` files. To restore colors, follow [Optional: Color the chassis in Blender](#-optional-color-the-chassis-in-blender) at the end of Part 1.

### 1. Export Assembly as Single Part (Excluding Propellers)

- **Remove the propellers** from the final assembly file you have created for the UAV.
- **Export the assembly file** for the entire model as a single part (without propellers).

### 2. Simplify the Exported Part

- **Open the exported part file.**
- **Delete all complex geometric bodies** as shown in the figures below.

> [!NOTE]
> We are simplifying the model visually by deleting the **bodies**. This does not affect the assembly’s mass distribution or inertia properties. The Chrono SolidWorks plugin often struggles with complex curves and small parts, and it may fail to export a usable `.obj` file.
  
<p align="center">
  <img src="images/solidworks-screenshots/step1/solidworks-remove-bodies-1.png" alt="Remove complex parts like the electronics">
</p>
<p align="center"><em>Remove complex parts like the electronics</em></p>

<p align="center">
  <img src="images/solidworks-screenshots/step1/solidworks-remove-bodies-3.png" alt="Remove complex parts like the flight computer">
</p>
<p align="center"><em>Remove complex parts like the flight computer</em></p>

<p align="center">
  <img src="images/solidworks-screenshots/step1/solidworks-remove-bodies-2.png" alt="Remove the internals of the motors">
</p>
<p align="center"><em>Remove the internals of the motors</em></p>

<p align="center">
  <img src="images/solidworks-screenshots/step1/solidworks-before-removal.png" alt="Internals of the motors before the removal of internal bodies">
</p>
<p align="center"><em>Internals of the motors before the removal of internal bodies</em></p>

<p align="center">
  <img src="images/solidworks-screenshots/step1/solidworks-after-removal.png" alt="Internals of the motors after the removal of internal bodies">
</p>
<p align="center"><em>Internals of the motors after the removal of internal bodies</em></p>

<p align="center">
  <img src="images/solidworks-screenshots/step1/solidworks-trim-screws.png" alt="Trim the screw threads on the motors by an extrusion cut">
</p>
<p align="center"><em>Trim the screw threads on the motors by an extrusion cut</em></p>

### 3. Combine and Save the Simplified Part

- **Combine the remaining bodies into a single body.**
- **Save the part file.**

<p align="center">
  <img src="images/solidworks-screenshots/step1/solidworks-convert-to-one-body.png" alt="Combine the bodies to a single body part">
</p>
<p align="center"><em>Combine the bodies to a single body part</em></p>

<p align="center">
  <img src="images/solidworks-screenshots/step1/solidworks-after-convert-to-one-body.png" alt="How it looks after the bodies are combined">
</p>
<p align="center"><em>How it looks after the bodies are combined</em></p>


### 4. Create Primitive Collision Shapes

- **Open the combined and simplified UAV body part** (without propellers).
- **Create primitive collision shapes** as needed.

<p align="center">
  <img src="images/solidworks-screenshots/step2/solidworks-collision-shape-after.png" alt="Create sketches about the potential collision zones">
</p>
<p align="center"><em>Create sketches about the potential collision zones</em></p>

<p align="center">
  <img src="images/solidworks-screenshots/step2/solidworks-collision-shape-creation.png" alt="Unpick the merge bodies option during extrusion">
</p>
<p align="center"><em>Unpick the merge bodies option during extrusion</em></p>

<p align="center">
  <img src="images/solidworks-screenshots/step2/solidworks-collision-final-shapes.png" alt="How collision shapes look in the tree">
</p>
<p align="center"><em>How collision shapes look in the tree</em></p>

### 5. Save and Exit

- **Save your changes.**
- **Exit the part file.**

### 6. Create a New Assembly for the creation of the Chrono assets

- **Open a new assembly file.**
- **Insert the simplified drone body part** you saved in step 5.
- **Import the propellers** according to their real-life positions.

### 7. Mate Propellers to Drone Body

- **Use concentric and coincident mates** to attach the propellers to the drone body.

<p align="center">
  <img src="images/solidworks-screenshots/step3/solidworks-mate-propellers.png" alt="Mate the propellers to the motor using concentric and coincident mates">
</p>
<p align="center"><em>Mate the propellers to the motor using concentric and coincident mates</em></p>


### 8. Sketch Motor Centers

- **After mating, open a sketch on the plane of the motors.**
- **Add points to represent the centers of each motor.**

### 9. Create Reference Frames for Motors

- **Create a coordinate system for each motor** using:  
  `Insert > Reference Geometry > Coordinate System`
- **Select each motor center point and place the axes.**

<p align="center">
  <img src="images/solidworks-screenshots/step3/solidworks-create-motor-frames.png" alt="Create motor frames">
</p>
<p align="center"><em>Create motor frames</em></p>

### 10. Set Drone Body as "Float"

- **Set the drone body part as "float"** (not fixed) in the assembly.

### 11. Prepare for chrono::SolidWorks Plugin

- **You are now ready to use the chrono::SolidWorks plugin.**
- **First, set the collision shapes.**

### 12. Assign Collision Shapes

- **Expand the drone part in the tree.**
- **Select the bodies that correspond to the collision shape extrusions** created in step 4.
- **Set them as primitive collision shapes.**

### 13. Export Model and Generate Code

- **Export the model.**
- **Generate C++ code for Project Chrono.** (The Python option is for PyChrono-based simulators, not this one.)
- The export folder contains a `<name>.cpp` / `<name>.h` file with all body, mate and marker data, and a `<name>_shapes/` folder with one mesh per body (`body_1_1.obj`, `body_2_1.obj`, …).

### 14. Rename the Meshes

The export names meshes after body numbers, but the platform code loads them by name. In the `<name>_shapes/` folder:

- Find the drone body's mesh: in the exported `.cpp`, look for the body whose name is your frame part, then its `SetFilename(shapes_dir + "body_N_1.obj")` line. Rename it to **`chassis.obj`**.
- Rename **one** propeller mesh to **`propeller.obj`** (all propellers share it) and delete the duplicates.
- Payload meshes can keep any name you like, for example `box.obj`; the payload code refers to them directly.

These names are what `vis_obj_name` points to in Part 2.

### 15. Done

- **You have completed the workflow.**

<p align="center">
  <img src="images/solidworks-screenshots/step4/solidworks-final-output-with-collision-shapes.png" alt="Final output of solidworks assembly after exporting to code.">
</p>
<p align="center"><em>Final output of solidworks assembly after exporting to code</em></p>

### 🎨 Optional: Color the chassis in Blender

SolidWorks colors are lost on export, so `chassis.obj` renders in a single color. Chrono reads colors from a `.mtl` material file next to the `.obj`, and [Blender](https://www.blender.org/) (free) can create one. All bundled platforms were colored this way: each `*_shapes/` folder contains the `chassis.blend` working file plus the exported `chassis.obj` and `chassis.mtl`.

1. **Import:** in a new Blender scene, delete the default cube, then use **File → Import → Wavefront (.obj)** and pick your `chassis.obj`. Keep the default import settings.
2. **Create materials:** select the mesh, open the **Material Properties** tab (red sphere icon), and click **New** for each color you need. Give each a clear name (`Frame`, `Battery`, …) and set its **Base Color**.
   > [!IMPORTANT]
   > Set the color in **Surface → Base Color**. The *Viewport Display* color is **not** exported.
3. **Assign colors:** press `Tab` for Edit Mode, then select the faces of a part. `L` over a part selects everything connected to it. Pick the material in the list and click **Assign**. Repeat for each part, and press `Tab` again when done.
4. **Do not move, rotate or scale the mesh.** Its coordinates must stay exactly as exported, or it will no longer line up with the collision shapes and motor frames.
5. **Export:** use **File → Export → Wavefront (.obj)** and save over `chassis.obj` in your `*_shapes/` folder. Keep the default axis settings, and make sure **Materials → Export** is ticked. This writes `chassis.obj` and `chassis.mtl` side by side, and the `.obj` refers to the `.mtl` by name, so keep both files together.
6. **Save** the scene as `chassis.blend` in the same folder so you can re-color later.

Run the simulator, and the chassis now shows your colors. Propeller color and transparency are set in code instead (`ConfigureUAVPropColor` / `ConfigureUAVPropOpacity`, see Part 2).

> [!NOTE]
> `.obj` files under `chrono-assets/` are stored with Git LFS. Make sure `git lfs` is installed before committing your new meshes.

---

# 🔍 Dissecting a Platform: the Tailsitter

The SolidWorks plugin gives you geometry files and a generated `.cpp` file full of numbers. A **platform** is the C++ class that turns those numbers into a UAV the simulator can fly. The best way to learn it is to read a working one, so this section walks through the tailsitter.

> [!NOTE]
> The simulator reports position and linear velocity in North–East–Down (NED). The Chrono world uses its own axes, and angular rates use local body axes. See [Coordinate Frames, Units, and Timing](Coordinate-Frames-Units-and-Timing) for the transforms and the distinction between the chassis reference point and center of mass.

### Where everything lives

| File | What it holds |
|---|---|
| `chrono-assets/models/tailsitter/tailsitter_shapes/` | Meshes used for visualization (`chassis.obj`, `propeller.obj`, …) |
| `chrono-assets/models/tailsitter/tailsitter.cpp` / `.h` | The raw SolidWorks export. Used **only as a reference** to copy numbers from; it is not compiled. |
| `include/sim-uav/sim-platforms/sim-tailsitter/sim-tailsitter.hpp` | The platform class and the order in which it is built |
| `src/sim-uav/sim-platforms/sim-tailsitter/sim-tailsitter.cpp` | One function per part: chassis, propellers, links, motors, aerodynamics, payload |

### Five C++ things you need to read this code

| You will see | It means |
|---|---|
| `_acsl_::_uav_::simuav<NOP>` | `::` walks into a namespace (a folder for names). `<NOP>` fills in a template parameter, here the number of propellers. |
| `chrono::ChVector3d(x, y, z)` | A 3-D vector: a position in metres or a direction. |
| `chrono::ChQuaternion<>(w, x, y, z)` | A rotation, written as a quaternion. `(1,0,0,0)` means no rotation. |
| `chrono::ChFramed(pos, rot)` | A coordinate frame: a position plus a rotation. |
| `vec.push_back(item)` / `vec.emplace_back(...)` | Appends an item to a list. |

---

## 1. The class and its build order (`sim-tailsitter.hpp`)

```cpp
namespace _acsl_ { namespace _tailsitter_ {

static constexpr int NOP = 4;                                   // number of propellers

class simtailsitter : public _acsl_::_uav_::simuav<NOP>         // inherit all the shared UAV machinery
{
public:
    simtailsitter(chrono::ChSystemNSC& sys)
        : _acsl_::_uav_::simuav<NOP>(sys, ::_acsl_::_uav_::_aerofoil_::AirFoilType::NACA0012)  // wing airfoil (NONE if no wings)
    {
        SetUAVPlatformName("tailsitter");
        SetupInertialNEDFrame();
        SetUAVShapesDir("../chrono-assets/models/tailsitter/tailsitter_shapes/");

        ConfigureTAILSITTERChassis();        // required
        ConfigureTAILSITTERProps();          // required
        ConfigureTAILSITTERLinks();          // required
        ConfigureTAILSITTERMotors();         // required
        ConfigureTAILSITTERAerodynamics();   // optional, only if the UAV has wings or surfaces
        // ConfigureTAILSITTERPayload();     // optional

        AddUAVToSystem();                    // always last
    }

    void ConfigureTAILSITTERChassis();
    void ConfigureTAILSITTERProps();
    void ConfigureTAILSITTERLinks();
    void ConfigureTAILSITTERMotors();
    void ConfigureTAILSITTERAerodynamics();
    void ConfigureTAILSITTERPayload();
};

} }
```

The constructor is the whole recipe. Every function in it runs once, top to bottom, when the simulator starts.

> [!IMPORTANT]
> **The order matters.** Propellers are attached to the chassis, links connect chassis and propellers, and motors sit on those links. Each step needs the one before it.

---

## 2. Chassis

Every part follows the same three-step pattern:

1. Fill a struct with numbers.
2. Hand each number to a `ConfigureUAV…` function.
3. Call `InitiateUAV…` to build it.

```cpp
void simtailsitter::ConfigureTAILSITTERChassis()
{
    _uav_::chassisstruct chassis_properties;                         // 1. a box to collect the numbers

    chassis_properties.init_pos  = chrono::ChVector3d(-0.820174552834782, 0.138326409126481, 0.0275871680500605);
    chassis_properties.init_rot  = chrono::ChQuaternion<>(1, 0, 0, 0);
    chassis_properties.mass      = 1.54332953655354;                                            // [kg]
    chassis_properties.InertiaXX = chrono::ChVector3d(0.151016870974707, 0.0512672876060956, 0.187965807814355);    // Ixx, Iyy, Izz
    chassis_properties.InertiaXY = chrono::ChVector3d(-5.06412826018973e-07, 6.54535930503061e-06, 1.71490800154151e-06); // Ixy, Ixz, Iyz
    chassis_properties.COM = chrono::ChFramed(chrono::ChVector3d(0.000260032975304549, 3.98043445694742e-05, 0.0115331100824462),
                                              chrono::ChQuaternion<>(1, 0, 0, 0));    // centre of mass (= the autopilot location)
    chassis_properties.vis_obj_name = "chassis.obj";                // mesh in the shapes folder

    // One collision box (the tailsitter has several; repeat this block for each)
    auto mat = chrono_types::make_shared<chrono::ChContactMaterialNSC>();
    chrono::ChMatrix33<> mr;                                        // box orientation (rotation matrix)
    mr(0,0)=1; mr(1,0)=0; mr(2,0)=0;
    mr(0,1)=0; mr(1,1)=0; mr(2,1)=-1;
    mr(0,2)=0; mr(1,2)=1; mr(2,2)=0;
    chrono::ChVector3d pos(0.222750060533507, -6.86347572278478E-05, 0.0529997453814312);   // box centre
    chrono::ChVector3d dim(0.06, 0.252699490762868, 1.5);                                    // box size
    auto col = chrono_types::make_shared<chrono::ChCollisionShapeBox>(mat, dim);
    chassis_properties.collision.emplace_back(col, chrono::ChFramed(pos, mr));

    ConfigureUAVChassisInitPos(chassis_properties.init_pos);       // 2. hand the numbers over
    ConfigureUAVChassisInitRot(chassis_properties.init_rot);
    ConfigureUAVChassisMass(chassis_properties.mass);
    ConfigureUAVChassisInertiaXX(chassis_properties.InertiaXX);
    ConfigureUAVChassisInertiaXY(chassis_properties.InertiaXY);
    ConfigureUAVChassisCOM(chassis_properties.COM);
    ConfigureUAVChassisOBJName(chassis_properties.vis_obj_name);
    ConfigureUAVChassisCollisionShapes(chassis_properties.collision);

    InitiateUAVChassis();                                           // 3. build it
}
```

**Where the numbers come from:** in the exported `tailsitter.cpp`, find the body that is your frame (here `frame_assembly_as_part_combined_w_collision_zones-1`). Then copy its `SetPos`, `SetRot`, `SetMass`, `SetInertiaXX/XY` and `SetFrameCOMToRef` values. The collision boxes come from the collision shapes you made in step 4 of the SolidWorks workflow.

---

## 3. Propellers

The same pattern, once per propeller. Propellers are numbered **1 to NOP**, not from 0.

```cpp
void simtailsitter::ConfigureTAILSITTERProps()
{
    _uav_::propstruct prop_properties;

    // ---- Propeller 1 ----
    prop_properties.init_pos  = chrono::ChVector3d(-0.597424492301443, 0.397257774369087, -0.0472628319499406);
    prop_properties.init_rot  = chrono::ChQuaternion<>(2.53545399382762e-15, 2.53545399382763e-15, -0.707106781186546, 0.707106781186549);
    prop_properties.mass      = 0.0;      // the tailsitter zeroes it (exported value: 0.0231 kg)
    prop_properties.InertiaXX = chrono::ChVector3d(0.000243481962218972, 2.00887421444941e-06, 0.000245256129385561);
    prop_properties.InertiaXY = chrono::ChVector3d(1.27126215242116e-05, 1.25226930519482e-14, 8.53229755274596e-15);
    prop_properties.COM = chrono::ChFramed(chrono::ChVector3d(-3.39798185223223e-09, -0.00151682657384863, 1.1268864500665e-09),
                                           chrono::ChQuaternion<>(1, 0, 0, 0));
    prop_properties.vis_obj_name = "propeller.obj";
    prop_properties.color   = _uav_::_prop_color_::BLACK;
    prop_properties.opacity = 0.4;

    ConfigureUAVPropInitPos(1, prop_properties.init_pos);
    ConfigureUAVPropInitRot(1, prop_properties.init_rot);
    ConfigureUAVPropMass(1, prop_properties.mass);
    ConfigureUAVPropInertiaXX(1, prop_properties.InertiaXX);
    ConfigureUAVPropInertiaXY(1, prop_properties.InertiaXY);
    ConfigureUAVPropCOM(1, prop_properties.COM);
    ConfigureUAVPropOBJName(1, prop_properties.vis_obj_name);
    ConfigureUAVPropColor(1, prop_properties.color);
    ConfigureUAVPropOpacity(1, prop_properties.opacity);

    // ---- Propellers 2, 3, 4: same block with their own numbers and index ----

    InitiateUAVProps();
}
```

> [!WARNING]
> The export numbers bodies in the order SolidWorks lists them (`body_1` = `16x5.4-1`, `body_2` = `16x5.4-4`, …), which is **not** necessarily your motor numbering. Match propellers by **position** to the motor numbering your flight controller uses.

---

## 4. Links (how the propellers attach)

In SolidWorks you mated each propeller to its motor with a **Concentric** mate and a **Coincident** mate. Chrono represents each of those mates as **two** constraints, so each propeller gets four entries. Copy them straight from the export: search it for `Mate constraint: Concentric1`.

```cpp
void simtailsitter::ConfigureTAILSITTERLinks()
{
    std::vector<_uav_::LinkData> link_data_vec;     // the list of all constraints

    // Concentric1: the propeller axis stays parallel to the motor axis ...
    link_data_vec.push_back(_uav_::LinkProperty<_uav_::LinkType::Parallel>{
        false, "Concentric1",                                   // flipped?, name
        GetUAVChassis().body, GetUAVProp(1).body,               // body A, body B
        chrono::ChVector3d(-0.597424492301444, 0.397257774369086, -0.0507628319499394),   // cA: point on A
        chrono::ChVector3d(-0.597424492301443, 0.397257774369087, -0.0487628319499406),   // cB: point on B
        chrono::ChVector3d(-3.50566874250047e-15, 5.22275672758959e-15, -1),              // dA: axis on A
        chrono::ChVector3d(-7.17134684968812e-15, -3.49148133884311e-15, -1)              // dB: axis on B
    });
    // ... and on the same line (lock x and y translation; everything else free)
    link_data_vec.push_back(_uav_::LinkProperty<_uav_::LinkType::Generic>{
        "Concentric1", GetUAVChassis().body, GetUAVProp(1).body,
        /* same cA, cB, dA, dB as above */
        true, true, false, false, false, false                  // lock: x, y, z, rot-x, rot-y, rot-z
    });

    // Coincident1: the propeller sits on the motor face (zero distance along the axis) ...
    link_data_vec.push_back(_uav_::LinkProperty<_uav_::LinkType::DistanceZ>{
        "Coincident1", GetUAVChassis().body, GetUAVProp(1).body,
        chrono::ChVector3d(-0.597424492301444, 0.397257774369086, -0.0457628319499394),   // cA
        chrono::ChVector3d(-0.597424492301443, 0.397257774369087, -0.0457628319499406),   // cB
        chrono::ChVector3d(7.17134684968812e-15, 3.49148133884311e-15, 1),                // dB
        0.0                                                                               // distance
    });
    // ... with the faces parallel
    link_data_vec.push_back(_uav_::LinkProperty<_uav_::LinkType::Parallel>{
        true, "Coincident1", GetUAVChassis().body, GetUAVProp(1).body,
        /* cA, cB, dA, dB from the export */
    });

    // ---- Repeat for Concentric2/Coincident2 ... Concentric4/Coincident4 ----

    LinkUAVBodies(link_data_vec);                   // build all constraints at once
}
```

| Export line | Becomes |
|---|---|
| `ChLinkMateParallel ... Initialize(bodyA, bodyB, flip, cA, cB, dA, dB)` | `LinkProperty<LinkType::Parallel>{flip, name, A, B, cA, cB, dA, dB}` |
| `ChLinkMateGeneric ... SetConstrainedCoords(x, y, z, rx, ry, rz)` | `LinkProperty<LinkType::Generic>{name, A, B, cA, cB, dA, dB, x, y, z, rx, ry, rz}` |
| `ChLinkMateDistanceZ ... Initialize(..., cA, cB, dB)` + distance | `LinkProperty<LinkType::DistanceZ>{name, A, B, cA, cB, dB, distance}` |

`Orthogonal` and `Fix` link types are also available (see `LinkType` in `include/sim-uav/sim-uav.hpp`).

---

## 5. Motors

Motors are what the controller drives. Each one needs:

- a spin direction
- a frame, at the motor marker from the export (`motor_1`, …)
- three **polynomials** that convert between the normalized throttle command (0–1, as on a Pixhawk), thrust in newtons, and rotor speed
- a torque constant

```cpp
void simtailsitter::ConfigureTAILSITTERMotors()
{
    _uav_::motorstruct motor_properties;

    motor_properties.ct         = 0.542418958461701;   // back-torque constant
    motor_properties.rps_scaler = 0.15;                // visual propeller spin only

    // TMotor F35A ESC + Velox V2808 1300Kv motor (8 coefficients, highest power first)
    motor_properties.newt2norm = (Eigen::VectorXd(8) << 2.4591731397119028E-10, /* ... */ -0.012240927327923512).finished(); // thrust [N]   -> command [-]
    motor_properties.norm2newt = (Eigen::VectorXd(8) << -1225.1452159827293,    /* ... */ 0.22158755108870978).finished();   // command [-] -> thrust [N]
    motor_properties.norm2rps  = (Eigen::VectorXd(8) << -32359.819235086237,    /* ... */ -30.701497890560272).finished();   // command [-] -> rotor speed

    // ---- Motor 1 ----
    motor_properties.spin_dir = _uav_::_motor_dir_::CCW;
    motor_properties.frame = chrono::ChFramed(chrono::ChVector3d(-0.597424492301397, 0.397257774369148, -0.0457628319499394),
                                              chrono::ChQuaternion<>(1, 0, 0, 0));
    ConfigureUAVMotorSpinDir(1, motor_properties.spin_dir);
    ConfigureUAVMotorFrame(1, motor_properties.frame);
    ConfigureUAVMotorNewt2Norm(1, motor_properties.newt2norm);
    ConfigureUAVMotorNorm2Newt(1, motor_properties.norm2newt);
    ConfigureUAVMotorNorm2RPS(1, motor_properties.norm2rps);
    ConfigureUAVMotorCt(1, motor_properties.ct);
    ConfigureUAVMotorRPSScaler(1, motor_properties.rps_scaler);

    // ---- Motors 2 (CCW), 3 (CW), 4 (CW): same block ----

    InitiateUAVMotors();
}
```

### 📈 Getting the motor polynomials: `matlab-scripts/motor-thrust-polynomial/`

The polynomials come from thrust-stand data for **your** motor and propeller combination. The MATLAB script `motor_thrust_polynomial.m` fits them for you:

1. Record four thrust-stand runs from a full battery: 0.05 → 1.0 normalized throttle in steps of 0.05, then 1.0 → 0.05, then both again. The full procedure is in the script's header.
2. Save them as an `.xlsx` workbook with four sheets in `data/`, following the format of the example files (`velox_v2808_1300kv.xlsx` and its `_rpm.xlsx` companion).
3. In the script, uncomment or add your motor's file name `F` and propeller diameter `parameters.D`, then run it.
4. Open `output/<motor>/<motor>_calibration.json` and copy the values across:

| JSON key | Goes into |
|---|---|
| `normalized_thrust_to_thrust_polynomial` | `motor_properties.norm2newt` |
| `thrust_to_normalized_thrust_polynomial` | `motor_properties.newt2norm` (and the controller's thrust polynomial, see [How to Add a Controller](How-to-Add-a-Controller)) |
| `normalized_thrust_to_rps_polynomial` | `motor_properties.norm2rps` |
| `estimated_Ct` | `motor_properties.ct` |

---

## 6. Aerodynamics (optional)

Aerodynamics are split into **chassis drag** (one per UAV) and any number of named **aerodynamic surfaces** (wings, stabilizers, …). A multicopter without wings can skip this function and use `AirFoilType::NONE` in the constructor.

```cpp
void simtailsitter::ConfigureTAILSITTERAerodynamics()
{
    // Chassis drag (treated as a flat plate)
    GetUAVChassisAerodynamics().air_density = 1.228;
    GetUAVChassisAerodynamics().chassis_drag_coefficient = 1.28;
    GetUAVChassisAerodynamics().chassis_body_surface_aera = 3.2126;   // top-view area

    std::vector<::_acsl_::_uav_::aerodynamicsurfacestruct> aerofoils;
    ::_acsl_::_uav_::aerodynamicsurfacestruct aerofoil;

    // Properties shared by both wings
    aerofoil.air_density    = 1.228;
    aerofoil.aerofoil_span  = 1.50;
    aerofoil.aerofoil_chord = 0.2;
    aerofoil.q_relative     = chrono::QuatFromAngleY(chrono::CH_PI_2);  // surface orientation wrt body NED
    aerofoil.lift_force_relative_vector = chrono::ChVector3d(-1, 0, 0); // lift acts along -X body
    aerofoil.drag_force_relative_vector = chrono::ChVector3d(0, 0, 1);  // drag acts along +Z body
    aerofoil.num_of_aero_centers = 10;                                  // force points along the span

    aerofoil.name = "lower_wing";
    aerofoil.p1 = chrono::ChVector3d(0.22251642,  0.75 + 0.00011867, 0.01801629);   // quarter-chord line, end 1
    aerofoil.p2 = chrono::ChVector3d(0.22251642, -0.75 + 0.00011867, 0.01801629);   // quarter-chord line, end 2
    aerofoils.push_back(aerofoil);

    aerofoil.name = "upper_wing";
    aerofoil.p1 = chrono::ChVector3d(-0.22251642,  0.75 + 0.00011867, 0.01801629);
    aerofoil.p2 = chrono::ChVector3d(-0.22251642, -0.75 + 0.00011867, 0.01801629);
    aerofoils.push_back(aerofoil);

    // ... right_stabilizer and left_stabilizer follow the same pattern ...

    ConfigureUAVAeroSurfaces(aerofoils);
}
```

The forces are applied every step only when **Chassis Drag** / **Wing Aero** are enabled on the GUI's Simulator settings tab (`aerodynamics:` in `sim-config.yaml`).

---

## 7. Payload (optional)

`ConfigureTAILSITTERPayload()` shows how to attach extra bodies: a box fixed to the chassis plus loose balls inside it. It creates each body with plain Chrono calls (`SetPos`, `SetMass`, …), registers it with `GetUAVBodyList().push_back(box)`, and joins it with `LinkUAVBodies(...)`. It is commented out in the constructor. Uncomment the call to fly with the payload.

---

## What the base class does for you

You only fill in numbers. The shared code in `include/sim-uav/sim-uav.hpp` and `src/sim-uav/sim-uav.tpp` handles the rest:

| Function | What it does |
|---|---|
| `InitiateUAVChassis()` / `InitiateUAVProps()` | Creates the Chrono bodies, meshes and collision shapes. |
| `LinkUAVBodies()` | Turns every `LinkProperty` into a Chrono constraint. |
| `InitiateUAVMotors()` | Creates the motor joint and the thrust and back-torque forces on the chassis. |
| `AddUAVToSystem()` | Adds every body and link to the physics engine. |
| `SetThrustSetPoint(i, cmd)` | Each step, turns the controller's normalized command into thrust, torque and spin, using your polynomials. |
| `GetUAVStateData()` | Position and linear velocity in NED, attitude relative to NED, and local angular rates for the controller and logs. |

---

# ➕ Adding Your Own UAV

The example below uses the tailsitter as a template for `myuav`. For a different airframe, choose a builder with a similar rotor layout and use its class structure to start. Set the new platform's rotor count, motor axes and spin directions, mass properties, contact geometry, and calibration from its own model. Add the aerodynamic surfaces and payload that belong to the airframe. See [Where each platform lives](Supported-Platforms-and-Controllers#where-each-platform-lives) and [Add a UAV](Simulator-Architecture-and-Execution-Flow#add-a-uav).

**1. Export and copy the assets.** Follow Part 1 above. Then put the meshes in `chrono-assets/models/myuav/myuav_shapes/` and keep the generated `.cpp`/`.h` next to them for reference.

**2. Copy the tailsitter files and rename them.**

```text
include/sim-uav/sim-platforms/sim-myuav/sim-myuav.hpp      <- from sim-tailsitter.hpp
src/sim-uav/sim-platforms/sim-myuav/sim-myuav.cpp          <- from sim-tailsitter.cpp
```

Rename the namespace (`_tailsitter_` → `_myuav_`), the class (`simtailsitter` → `simmyuav`), the include guard, and the `ConfigureTAILSITTER…` functions. Set `NOP`, the platform name, and the shapes directory. Use `AirFoilType::NONE` if there are no wings.

**3. Fill in the numbers** for the chassis, propellers, links and motors from the export (sections 2–5), and the motor polynomials from the MATLAB script.

**4. Register the platform.**

- **`include/sim-uav/sim-platforms/sim-platforms.hpp`:**

  ```cpp
  #include "sim-myuav.hpp"                                    // a) include

  bool myuav{};                                               // b) flag in struct platforms (name = YAML key)

  {"myuav", myuav},                                           // c) entry in asVectorRef()

  else if (active == "myuav") {                               // d) branch in createSelectedUAV()
      _message_::SIMULATOR_INFO("[SIMBRG]: ATTACHING MYUAV TO THE PHYSICS SYSTEM");
      return std::unique_ptr< ::_acsl_::_uav_::simuavbase >( new ::_acsl_::_myuav_::simmyuav(sys) );
  }
  ```

- **`CMakeLists.txt`:**

  ```cmake
  include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include/sim-uav/sim-platforms/sim-myuav)
  include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include/sim-uav/sim-platforms/sim-myuav/controllers)
  # ...and in the source list:
     ${CMAKE_CURRENT_SOURCE_DIR}/src/sim-uav/sim-platforms/sim-myuav/sim-myuav.cpp
  ```

- **`config/sim-config.yaml`:** add `myuav: false` under `platform:`.

- **`sim-bridge.cpp`:** only needed if your platform requires special handling at runtime.

**5. Add a controller.** The plant builder defines the simulated mass, inertia, rotor geometry, and motor calibration. The controller's parameter header defines the nominal model used for feedback, prediction, or allocation. Set those assumptions deliberately and verify that the controller's motor order and commands match the plant's actuator interface. Select the ordinary or biplane attitude and rate fields expected by the controller. See [How to Add a Controller](How-to-Add-a-Controller), [Where to make a change](Simulator-Architecture-and-Execution-Flow#where-to-make-a-change), and [Ordinary and biplane angular coordinates](Coordinate-Frames-Units-and-Timing#ordinary-and-biplane-angular-coordinates).

**6. Build and verify a first flight.** In the GUI, click **Build**, then pick `myuav` and its controller on **Settings → Simulator**. Run one MIL flight with a reference supported by the controller. Check startup alignment and verify rotor numbering against the controller's output order. Compare the first logged position with the configured initial placement, accounting for the first simulation step and the offset between the chassis reference point and its center of mass. Confirm the selected controller and expected motor channels in the logs. [Position and velocity refer to physical points](Coordinate-Frames-Units-and-Timing#position-and-velocity-refer-to-physical-points) · [Find the run and choose the log](Reading-and-Preserving-Simulation-Results#find-the-run-and-choose-the-log) · [How to Use the Simulator](How-to-Use-the-Simulator).

> [!TIP]
> If the UAV falls apart or jitters at startup, check the links first: a missing or flipped constraint is the most common mistake. Turning on `render_all_COG_frames` and `render_prop_frames` (Visualization tab) helps you spot misplaced bodies.

---

## 📝 License

The Chrono Project SolidWorks plug-in is licensed under the BSD 3-Clause License. See the [![BSD License](https://img.shields.io/badge/License-BSD%203--Clause-blue.svg)](https://github.com/projectchrono/chrono-solidworks/blob/master/LICENSE) for details.

---

## Technical details

[Assets reference](Assets-Reference) · [C++ headers and interfaces reference](Cpp-Headers-Reference) · [C++ implementation reference](Cpp-Source-Reference). See [Technical Reference](Technical-Reference) for all detailed guides.

