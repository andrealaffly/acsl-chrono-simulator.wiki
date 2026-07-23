## 🛸 Platform Setup - Example Workflow

This example uses a quadrotor biplane designed at the Advanced Control Systems Lab (ACSL), Virginia Tech.

> [!NOTE]
> If you have not already installed the SolidWorks Plugin, please refer to [SolidWorks Plugin](Solid-Plugin) for installation instructions, as the steps below assume it is already installed.

> [!TIP]
> Exported models can be imported into Chrono for simulation. However, color information from SolidWorks is not preserved in the `.obj` files. To restore colors, follow the [Blender post-processing instructions]().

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
  <img src="images/solidworks-screenshots/step2/solidworks-collision-shape-after.png" alt="Create sketches about the potentional collision zones">
</p>
<p align="center"><em>Create sketches about the potentional collision zones</em></p>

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

- **Create reference frames for the motors** using:  
  `Insert > New Reference Frame > Axis`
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
- **Generate code (choose C++ or Python) for Project Chrono** based on your preferred language.

### 14. Done

- **You have completed the workflow.**

<p align="center">
  <img src="images/solidworks-screenshots/step4/solidworks-final-output-with-collision-shapes.png" alt="Final output of solidworks assembly after exporting to code.">
</p>
<p align="center"><em>Final output of solidworks assembly after exporting to code</em></p>

# UAV API Documentation

This API is designed to make a new UAV platform easy to build once the CAD model has been exported from the Chrono SolidWorks plugin. In the typical workflow, the plugin produces the geometry files together with generated C++ data that define positions, inertias, reference frames, and other rigid-body properties; those exported values are then refactored into the UAV API setup functions for a specific platform.

For a platform such as the tailsitter, the exported assets are organized in a dedicated model directory, for example `chrono-assets/models/tailsitter`, with the mesh files placed in `chrono-assets/models/tailsitter/tailsitter_shapes` and the generated SolidWorks/Chrono source files retained alongside them as a reference during refactoring.

A representative folder layout is:

```text
chrono-assets/models/tailsitter
chrono-assets/models/tailsitter/tailsitter_shapes
chrono-assets/models/tailsitter/tailsitter_shapes/box_collision.obj
chrono-assets/models/tailsitter/tailsitter_shapes/box.obj
chrono-assets/models/tailsitter/tailsitter_shapes/chassis.obj
chrono-assets/models/tailsitter/tailsitter_shapes/propeller.obj
chrono-assets/models/tailsitter/tailsitter.cpp
chrono-assets/models/tailsitter/tailsitter.h
```

The main advantage of this API is that it centralizes repeated simulation tasks that would otherwise need to be reimplemented for every vehicle: body creation, propeller setup, motor creation, aerodynamic force handling, link construction, payload attachment, system registration, state extraction, and control application are all exposed through a consistent interface. When the Chrono SolidWorks export has been prepared correctly, most of the implementation work reduces to copying and refactoring the generated values into the appropriate configuration functions, which makes new UAV definitions much faster to develop and easier to maintain.

The API is also intentionally modular. The getter functions expose the chassis, propellers, motors, links, aerodynamics data, and runtime states through structured access points, while the `mstates` serializer supports straightforward CSV-style logging for downstream analysis and debugging.

---

## Source files

This documentation refers to the following project files:

- Base API declarations: `include/sim-uav/sim-uav.hpp`
- Base API template implementation: `src/sim-uav/sim-uav.tpp`
- Tailsitter class declaration: `include/sim-uav/sim-platforms/sim-tailsitter/sim-tailsitter.hpp`
- Tailsitter class implementation: `src/sim-uav/sim-platforms/sim-tailsitter/sim-tailsitter.cpp`

---

## Architecture

The implementation is split into a generic base API and a platform-specific derived class.

### Base layer

The abstract interface `simuavbase` defines the public UAV API, including platform naming, frame access, object access, system registration, state reporting, actuator commands, and aerodynamic updates.

File:
- `include/sim-uav/sim-uav.hpp`

Example:

```cpp
class simuavbase {
public:
    virtual void SetUAVPlatformName(std::string name) = 0;
    virtual std::string GetUAVPlatformName() const = 0;
    virtual chrono::ChSystemNSC& getPhysicsSystem() = 0;
    virtual std::string GetUAVShapesDir() const = 0;
    virtual int GetPropCount() = 0;
    virtual chrono::ChFrame<> GetInertialNEDFrame() = 0;
    virtual std::shared_ptr<chrono::ChBodyAuxRef> GetInertialNEDFrameAuxBody() = 0;
    virtual chassisstruct& GetUAVChassis() = 0;
    virtual aerodynamicstruct& GetUAVAerodynamics() = 0;
    virtual propstruct& GetUAVProp(size_t idx) = 0;
    virtual motorstruct& GetUAVMotor(size_t idx) = 0;
    virtual void AddUAVToSystem() = 0;
    virtual mstates GetUAVStateData() = 0;
    virtual mstates GetUAVPropStateData(size_t idx) = 0;
    virtual void SetActuator(size_t idx, double thrust, double torque, double rpm) = 0;
    virtual void SetThrustSetPoint(size_t idx, double thrustSP) = 0;
    virtual void SetControlInputAtCOM(double u1, double u2, double u3, double u4) = 0;
    virtual void SetChassisDrag() = 0;
    virtual void SetUAVTailSitterWingLiftDrag() = 0;
};
```

The templated class `simuav<nop>` implements this API and stores the common internal data structures: the chassis, aerodynamics model, propeller array, motor array, body list, and link list.

File:
- `include/sim-uav/sim-uav.hpp`

Example:

```cpp
template <int nop>
class simuav : public simuavbase, public acsl::uav::aerofoil::simairfoil {
private:
    chrono::ChSystemNSC& mphysics;
    std::string name;
    std::string shapesdir;
    std::shared_ptr<chrono::ChBodyAuxRef> InertialFrameNED;
    chassisstruct chassis;
    aerodynamicstruct aerodynamics;
    std::array<propstruct, nop> props;
    std::array<motorstruct, nop> motors;
    std::vector<LinkData> links;
    std::vector<std::shared_ptr<chrono::ChBodyAuxRef>> bodylist;
    std::vector<std::shared_ptr<chrono::ChLinkBase>> linklist;
};
```

### Platform layer

The `simtailsitter` class is a concrete example of how to implement a platform by inheriting from the templated base class with `NOP = 4`.

File:
- `include/sim-uav/sim-platforms/sim-tailsitter/sim-tailsitter.hpp`

Example:

```cpp
#define NOP 4

class simtailsitter : public acsl::uav::simuav<NOP> {
public:
    simtailsitter(chrono::ChSystemNSC& sys);

    void ConfigureTAILSITTERChassis();
    void ConfigureTAILSITTERProps();
    void ConfigureTAILSITTERLinks();
    void ConfigureTAILSITTERMotors();
    void ConfigureTAILSITTERAerodynamics();
    void ConfigureTAILSITTERPayload();
};
```

---

## Setup workflow

A new UAV class should be built by refactoring exported CAD values into a predictable setup sequence. The tailsitter constructor documents this order explicitly and serves as the reference implementation for new platforms.

File:
- `include/sim-uav/sim-platforms/sim-tailsitter/sim-tailsitter.hpp`

Constructor order:

```cpp
SetUAVPlatformName("tailsitter");
SetupInertialNEDFrame();
SetUAVShapesDir("../chrono-assets/models/tailsitter/tailsitter_shapes/");
ConfigureTAILSITTERChassis();
ConfigureTAILSITTERProps();
ConfigureTAILSITTERLinks();
ConfigureTAILSITTERMotors();
ConfigureTAILSITTERAerodynamics();
ConfigureTAILSITTERPayload();
AddUAVToSystem();
```

> [!IMPORTANT]
> The order of these functions matters. The code comments in the tailsitter constructor explicitly warn that initialization depends on this sequence, especially for the inertial frame, shape directory, chassis, propellers, links, motors, and final system registration.

### Why this flow is useful

This pattern cleanly separates:
- exported model values,
- base API configuration hooks,
- object creation,
- physics-system registration.

That separation is what makes the API reusable across different UAV geometries while still keeping the platform-specific code compact and readable.

---

## Asset import workflow

After the Chrono SolidWorks export is generated, the object meshes and generated source files should be copied into a platform-specific asset folder. The tailsitter implementation then points the API to the shapes directory through `SetUAVShapesDir(...)`, and the derived setup functions reuse filenames such as `chassis.obj`, `propeller.obj`, and `box.obj` when creating Chrono visual and collision objects.

Files:
- `include/sim-uav/sim-platforms/sim-tailsitter/sim-tailsitter.hpp`
- `src/sim-uav/sim-platforms/sim-tailsitter/sim-tailsitter.cpp`

Example:

```cpp
SetUAVShapesDir("../chrono-assets/models/tailsitter/tailsitter_shapes/");
```

```cpp
chassisproperties.visobjname = "chassis.obj";
propproperties.visobjname = "propeller.obj";
boxshape->SetFilename(this->GetUAVShapesDir() + "box.obj");
```

> [!NOTE]
> In practice, the generated `tailsitter.cpp` and `tailsitter.h` from the SolidWorks plugin act as the source of truth for mass properties, COM offsets, link coordinates, and other hard-coded geometry values that are later migrated into the API setup functions.

---

## Public API

The public API is defined in the base interface and implemented in the templated class. It covers naming, system access, geometry access, state reporting, actuation, and aerodynamic updates.

File:
- `include/sim-uav/sim-uav.hpp`

Key functions:

- `SetUAVPlatformName(std::string name)`
- `GetUAVPlatformName() const`
- `getPhysicsSystem()`
- `GetUAVShapesDir() const`
- `GetPropCount()`
- `GetInertialNEDFrame()`
- `GetInertialNEDFrameAuxBody()`
- `GetUAVChassis()`
- `GetUAVAerodynamics()`
- `GetUAVProp(size_t idx)`
- `GetUAVMotor(size_t idx)`
- `GetUAVBodyList()`
- `GetUAVLinkList()`
- `AddUAVToSystem()`
- `GetUAVStateData()`
- `GetUAVPropStateData(size_t idx)`
- `SetActuator(size_t idx, double thrust, double torque, double rpm)`
- `SetThrustSetPoint(size_t idx, double thrustSP)`
- `SetControlInputAtCOM(double u1, double u2, double u3, double u4)`
- `SetChassisDrag()`
- `SetUAVTailSitterWingLiftDrag()`

### Getter-based modularity

One of the strongest design choices in this API is the direct getter-based access to simulation subsystems. The chassis, propellers, motors, aerodynamic state, body list, and link list can all be retrieved through explicit accessors, which makes debugging, logging, and platform customization straightforward without breaking the class structure.

Example:

```cpp
virtual chassisstruct& GetUAVChassis() = 0;
virtual aerodynamicstruct& GetUAVAerodynamics() = 0;
virtual propstruct& GetUAVProp(size_t idx) = 0;
virtual motorstruct& GetUAVMotor(size_t idx) = 0;
virtual std::vector<std::shared_ptr<chrono::ChBodyAuxRef>>& GetUAVBodyList() = 0;
virtual std::vector<std::shared_ptr<chrono::ChLinkBase>>& GetUAVLinkList() = 0;
```

File:
- `include/sim-uav/sim-uav.hpp`

---

## Protected setup API

The protected API provides the actual hooks used by derived classes to refactor exported CAD data into simulation objects. These functions configure the chassis, propellers, motors, links, and aerodynamic properties before the final registration step.

File:
- `include/sim-uav/sim-uav.hpp`

Representative examples:

```cpp
virtual void SetUAVShapesDir(std::string dir) = 0;
virtual void SetupInertialNEDFrame() = 0;
virtual void ConfigureUAVChassisInitPos(chrono::ChVector3d pos) = 0;
virtual void ConfigureUAVChassisMass(double mass) = 0;
virtual void ConfigureUAVChassisCOM(chrono::ChFrame<> COM) = 0;
virtual void InitiateUAVChassis() = 0;
virtual void ConfigureUAVPropInitPos(size_t idx, chrono::ChVector3d pos) = 0;
virtual void ConfigureUAVMotorNorm2Newt(size_t idx, Eigen::VectorXd poly) = 0;
virtual void InitiateUAVMotors() = 0;
virtual void LinkUAVBodies(const std::vector<LinkData>& linkdatavec) = 0;
virtual void ConfigureUAVTailSitterWingAeroCenters(
    int wingid, int numcentersperwing, chrono::ChVector3d p1, chrono::ChVector3d p2) = 0;
```

> [!IMPORTANT]
> The implementation consistently separates **configuration** from **initiation**. Values are configured first, then the corresponding `Initiate...` function creates the Chrono objects, and only after that are the bodies and links added to the physics system through `AddUAVToSystem()`.

---

## Core setup steps

### 1. Inertial NED frame

The inertial NED frame is a required first step. The base implementation creates a fixed Chrono body at the world origin, rotates it into the NED convention, and immediately adds it to the physics system.

File:
- `src/sim-uav/sim-uav.tpp`

Example:

```cpp
InertialFrameNED = chrono_types::make_shared<chrono::ChBodyAuxRef>();
InertialFrameNED->SetName("ned-frame");
InertialFrameNED->SetFixed(true);
InertialFrameNED->SetPos(chrono::ChVector3d(0, 0, 0));
InertialFrameNED->SetRot(shared::transformations::GetChronoOrientaitonFromNED());
mphysics.Add(GetInertialNEDFrameAuxBody());
```

> [!WARNING]
> The implementation notes explicitly state that this should be called before any other major UAV setup step because later transforms and state calculations depend on a valid inertial reference frame.

### 2. Chassis creation

The chassis is configured from exported values such as initial pose, mass, inertia, COM, visual mesh name, and collision geometry. The tailsitter example shows these values being assembled in a local struct and then passed into the base helper functions before calling `InitiateUAVChassis()`.

File:
- `src/sim-uav/sim-platforms/sim-tailsitter/sim-tailsitter.cpp`

Example:

```cpp
ConfigureUAVChassisInitPos(chassisproperties.initpos);
ConfigureUAVChassisInitRot(chassisproperties.initrot);
ConfigureUAVChassisMass(chassisproperties.mass);
ConfigureUAVChassisInertiaXX(chassisproperties.InertiaXX);
ConfigureUAVChassisInertiaXY(chassisproperties.InertiaXY);
ConfigureUAVChassisCOM(chassisproperties.COM);
ConfigureUAVChassisOBJName(chassisproperties.visobjname);
ConfigureUAVChassisCollisionShapes(chassisproperties.collision);
InitiateUAVChassis();
```

The base implementation of `InitiateUAVChassis()` also creates several important helper objects: the `biplaneframe` marker, the chassis drag frame, the chassis drag forces, and the center-of-mass thrust/torque inputs used by `SetControlInputAtCOM(...)`.

File:
- `src/sim-uav/sim-uav.tpp`

Example:

```cpp
chassis.comthrust = chrono_types::make_shared<chrono::ChForce>();
chassis.comMx = chrono_types::make_shared<chrono::ChForce>();
chassis.comMy = chrono_types::make_shared<chrono::ChForce>();
chassis.comMz = chrono_types::make_shared<chrono::ChForce>();
```

### 3. Propeller creation

Each propeller is configured through per-propeller helper calls and then created through `InitiateUAVProps()`.

File:
- `src/sim-uav/sim-platforms/sim-tailsitter/sim-tailsitter.cpp`

Example:

```cpp
ConfigureUAVPropInitPos(1, propproperties.initpos);
ConfigureUAVPropInitRot(1, propproperties.initrot);
ConfigureUAVPropMass(1, propproperties.mass);
ConfigureUAVPropInertiaXX(1, propproperties.InertiaXX);
ConfigureUAVPropInertiaXY(1, propproperties.InertiaXY);
ConfigureUAVPropCOM(1, propproperties.COM);
ConfigureUAVPropOBJName(1, propproperties.visobjname);
ConfigureUAVPropColor(1, propproperties.color);
ConfigureUAVPropOpacity(1, propproperties.opacity);
```

The common implementation then creates the Chrono body, loads the propeller mesh from the shapes directory, optionally adds collisions, and stores the body for later registration.

File:
- `src/sim-uav/sim-uav.tpp`

Example:

```cpp
props[idx].body = chrono_types::make_shared<chrono::ChBodyAuxRef>();
props[idx].body->SetName("propeller" + std::to_string(idx + 1));
bodylist.push_back(props[idx].body);
```

### 4. Link construction

The link layer captures the mating relationships exported from CAD and rebuilds them as Chrono constraints. The tailsitter implementation populates a vector of `LinkData` variants using combinations of `Parallel`, `Generic`, and `DistanceZ` constraints between the chassis and each propeller.

File:
- `src/sim-uav/sim-platforms/sim-tailsitter/sim-tailsitter.cpp`

Example:

```cpp
linkdatavec.push_back(uavLinkProperty(
    uavLinkType::Parallel, false, "Concentric1",
    GetUAVChassis().body, GetUAVProp(1).body,
    chrono::ChVector3d(...), chrono::ChVector3d(...),
    chrono::ChVector3d(...), chrono::ChVector3d(...)));
```

The base implementation resolves each variant with `std::visit`, creates the corresponding Chrono link object, names it, and appends it to the internal `linklist`.

File:
- `src/sim-uav/sim-uav.tpp`

Example:

```cpp
std::visit([&](const auto& prop) {
    std::shared_ptr<chrono::ChLinkBase> link;
    // create Parallel / Generic / DistanceZ / Orthogonal
    linklist.push_back(link);
}, linkdata);
```

### 5. Motor creation

The motor setup is one of the main API conveniences. Instead of manually creating and wiring motor links and forces for every platform, the derived class only needs to provide spin direction, frame, polynomial fits, torque constant, and visualization scaler.

Files:
- `src/sim-uav/sim-platforms/sim-tailsitter/sim-tailsitter.cpp`
- `src/sim-uav/sim-uav.tpp`

Example:

```cpp
ConfigureUAVMotorSpinDir(1, motorproperties.spindir);
ConfigureUAVMotorFrame(1, motorproperties.frame);
ConfigureUAVMotorNewt2Norm(1, motorproperties.newt2norm);
ConfigureUAVMotorNorm2Newt(1, motorproperties.norm2newt);
ConfigureUAVMotorNorm2RPS(1, motorproperties.norm2rps);
ConfigureUAVMotorCt(1, motorproperties.ct);
ConfigureUAVMotorRPSScaler(1, motorproperties.rpsscaler);
InitiateUAVMotors();
```

The implementation automatically creates:
- a rotational speed motor,
- a constant speed function,
- a thrust force applied to the chassis,
- a back-torque force applied to the chassis.

Example:

```cpp
motors[idx].motor  = chrono_types::make_shared<chrono::ChLinkMotorRotationSpeed>();
motors[idx].speed  = chrono_types::make_shared<chrono::ChFunctionConst>();
motors[idx].thrust = chrono_types::make_shared<chrono::ChForce>();
motors[idx].torque = chrono_types::make_shared<chrono::ChForce>();
```

### 6. Aerodynamics

The API also centralizes aerodynamic setup and runtime force application. In the tailsitter example, the platform defines chassis drag properties, air density, wing span/chord, and wing aerodynamic centers through base helper functions.

File:
- `src/sim-uav/sim-platforms/sim-tailsitter/sim-tailsitter.cpp`

Example:

```cpp
GetUAVAerodynamics().chassisdragcoefficient = 1.28;
GetUAVAerodynamics().chassisbodysurfaceaera = 3.2126;
GetUAVAerodynamics().airdensity = 1.228;
GetUAVAerodynamics().aerofoilspan = 1.5;
GetUAVAerodynamics().aerofoilchord = 0.2;

ConfigureUAVTailSitterWingAeroCenters(
    1, 10,
    chrono::ChVector3d(0.22251642,  0.75 - 0.00011867, 0.01801629),
    chrono::ChVector3d(0.22251642, -0.75 - 0.00011867, 0.01801629));
```

The common implementation then creates aerodynamic center markers and per-center lift/drag force objects attached to the chassis, which are later updated at runtime by `SetUAVTailSitterWingLiftDrag()`.

File:
- `src/sim-uav/sim-uav.tpp`

Example:

```cpp
auto liftforce = chrono_types::make_shared<chrono::ChForce>();
auto dragforce = chrono_types::make_shared<chrono::ChForce>();
this->GetUAVChassis().body->AddForce(liftforce);
this->GetUAVChassis().body->AddForce(dragforce);
```

### 7. Payloads

Payload handling is another example of why the API is useful: a derived platform can attach extra rigid bodies and links without disturbing the common UAV setup pattern. The tailsitter adds a box payload, registers it in the internal body list, constrains it to the chassis, and also adds several free spheres directly to the physics system.

File:
- `src/sim-uav/sim-platforms/sim-tailsitter/sim-tailsitter.cpp`

Example:

```cpp
this->GetUAVBodyList().push_back(box);
this->LinkUAVBodies(linkdatavec);
this->getPhysicsSystem().Add(sphereBody);
this->getPhysicsSystem().Add(sphereBody1);
this->getPhysicsSystem().Add(sphereBody2);
this->getPhysicsSystem().Add(sphereBody3);
```

### 8. Final registration

The last major setup step is `AddUAVToSystem()`. The common implementation iterates over the internally stored bodies and links and adds them to the Chrono system.

File:
- `src/sim-uav/sim-uav.tpp`

Example:

```cpp
for (auto body : bodylist) {
    if (body) mphysics.Add(body);
}

for (auto link : linklist) {
    if (link) mphysics.Add(link);
}
```

> [!WARNING]
> `AddUAVToSystem()` should be called only after the chassis, props, links, motors, aerodynamics, and any payload-specific bodies or joints have been fully configured and initialized.

---

## State access and logging

The API is built to support structured runtime inspection. Both the full UAV and each propeller expose their state through the `mstates` structure, which stores time, position, velocity, acceleration, Euler angles, quaternions, angular rates, forces, and torques in the NED/body frames.

Files:
- `include/sim-uav/sim-uav.hpp`
- `src/sim-uav/sim-uav.tpp`

Example:

```cpp
mstates GetUAVStateData() override;
mstates GetUAVPropStateData(size_t idx) override;
```

Logging is simplified by `SerializeStateData(...)`, which writes a CSV-compatible record in a fixed order.

File:
- `include/sim-uav/sim-uav.hpp`

Example:

```cpp
void SerializeStateData(std::ostringstream& oss) const {
    oss << time << ","
        << pos.x() << "," << pos.y() << "," << pos.z() << ","
        << vel.x() << "," << vel.y() << "," << vel.z() << ","
        << acc.x() << "," << acc.y() << "," << acc.z() << ","
        << eul.x() << "," << eul.y() << "," << eul.z() << ","
        << tauJ.x() << "," << tauJ.y() << "," << tauJ.z() << ",";
}
```

This is one of the reasons the API is advantageous for research code: it combines direct physical access with reusable logging and consistent state extraction routines.

---

## Runtime control

The runtime control layer supports both low-level motor actuation and higher-level center-of-mass force/moment commands.

Files:
- `include/sim-uav/sim-uav.hpp`
- `src/sim-uav/sim-uav.tpp`

Main interfaces:

```cpp
virtual void SetActuator(size_t idx, double thrust, double torque, double rpm) = 0;
virtual void SetThrustSetPoint(size_t idx, double thrustSP) = 0;
virtual void SetControlInputAtCOM(double u1, double u2, double u3, double u4) = 0;
```

The normalized-thrust path is especially useful because the API converts a single command into thrust, back-torque, and propeller speed using configured polynomials.

Example:

```cpp
auto thrust = shared::compute::evaluatePolynomial(motors[idx - 1].norm2newt, thrustSP);
auto torque = 0.15 * motors[idx - 1].ct * thrust;
auto rps    = motors[idx - 1].rpsscaler *
              shared::compute::evaluatePolynomial(motors[idx - 1].norm2rps, thrustSP);

this->SetActuator(idx, thrust, torque, rps);
```

> [!WARNING]
> `SetThrustSetPoint()` requires the `norm2newt` and `norm2rps` polynomial vectors to be configured first. The implementation explicitly raises simulator errors when these are missing.

---

## Indexing convention

The API uses **1-based indexing** for propellers and motors, even though the underlying arrays are zero-based.

File:
- `src/sim-uav/sim-uav.tpp`

Example:

```cpp
if (idx == 0 || idx > nop) {
    std::ostringstream oss;
    oss << "SIMUAV PROPELLER INDEX OUT OF RANGE. VALID RANGE IS 1 TO "
        << nop << ", REQUESTED " << idx;
    message::SIMULATOR_ERROR(oss.str());
}
```

> [!WARNING]
> Always pass indices in the range `1..NOP`. Passing `0` or an out-of-range index triggers the error path in `CheckUAVPropRequest(...)`.

---

## Important implementation notes

### Use the exported CAD values directly

The tailsitter setup code is written around explicit numerical values for:
- initial positions,
- initial orientations,
- masses,
- inertias,
- COM frames,
- collision shapes,
- motor frames,
- mate-link coordinates,
- aerodynamic-center endpoints.

This is exactly why the Chrono SolidWorks export is useful: once the export instructions have been followed correctly, the generated values can be transferred into the API with minimal interpretation and much less manual modeling effort.

### The API manages repeated simulation features

The base implementation already handles:
- inertial NED frame creation,
- chassis creation,
- propeller creation,
- motor creation,
- aerodynamic markers and forces,
- link creation,
- body/link registration,
- runtime force and torque application,
- state extraction and logging.

That saves a large amount of repeated setup code in each new UAV class and makes the simulation stack more uniform across platforms.

### The API is modular by design

The API is organized around getter functions and small setup hooks rather than one large platform-specific monolith. That makes it easier to:
- inspect and tune individual subsystems,
- attach platform-specific payloads,
- swap motor and aerodynamic data,
- extend a platform without changing the common infrastructure.

---

## Common warnings

> [!IMPORTANT]
> Follow the constructor setup order used by `simtailsitter`; the source comments explicitly state that the order matters.

> [!WARNING]
> Call `SetupInertialNEDFrame()` before any state-dependent or transform-dependent setup step.

> [!WARNING]
> Configure all chassis, propeller, and motor values before calling `InitiateUAVChassis()`, `InitiateUAVProps()`, and `InitiateUAVMotors()`.

> [!WARNING]
> `AddUAVToSystem()` should be the final registration step after all bodies and links have been prepared.

> [!WARNING]
> Propeller and motor access is 1-based, not 0-based.

> [!WARNING]
> `SetThrustSetPoint()` requires valid motor polynomial fits; missing fit vectors trigger simulator errors.

---

## Minimal pattern for a new platform

A new platform should follow the same structure as the tailsitter: inherit from `simuav<nop>`, set the name and shapes directory, refactor exported CAD values into setup functions, then register the full UAV with the Chrono system.

Example:

```cpp
class simmyuav : public acsl::uav::simuav<NOP> {
public:
    simmyuav(chrono::ChSystemNSC& sys)
        : acsl::uav::simuav<NOP>(sys, acsl::uav::aerofoil::AirFoilType::NONE) {

        SetUAVPlatformName("my-uav");
        SetupInertialNEDFrame();
        SetUAVShapesDir("../chrono-assets/models/my-uav/my-uav_shapes/");

        ConfigureMYUAVChassis();
        ConfigureMYUAVProps();
        ConfigureMYUAVLinks();
        ConfigureMYUAVMotors();
        ConfigureMYUAVAerodynamics();
        ConfigureMYUAVPayload();

        AddUAVToSystem();
    }
};
```

---

## 📝 License

The Chrono Project SolidWorks plug-in is licensed under the BSD 3-Clause License. See the [![BSD License](https://img.shields.io/badge/License-BSD%203--Clause-blue.svg)](https://github.com/projectchrono/chrono-solidworks/blob/master/LICENSE) for details.

---