The following tutorial focuses on creating a new Reveal *package* or *scenario* with support for simulating the scenario in Gazebo.  The tutorial will describe the package structure as well as the processes of defining a scenario, implementing controllers and analyzers, and importing data into the Reveal database.

# Reveal Packages

Reveal scenarios are encapsulated in individual *packages*.  A Reveal package consists of the scenario definition, a set of simulator agnostic controllers, simulator specific interfaces bridging the agnositic controllers, and a set of analyzers designed to objectively assess simulation performance for the associated scenario.  A scenario also requires a set of baseline model data to be used for comparative performance assessment.

# Package Directory Structure

The following section will describe the directory structure of a package.  There are certain files and paths that are required for the package structure and others that are up to the package developer.  Locations that are required will be noted in detail.  In the file system frameworks presented below, directories will be denoted with a trailing slash to more easily distinguish them from files.

A package is maintained in a directory structure relative to the REVEAL_PACKAGES_PATH [environment variable](Home#environmental-configuration) which will be denoted as `<root-package-path>` in the following examples.  Each package resides in its own subdirectory of the `<root-package-path>` and will be denoted as `<package-directory>`.  The name of the `<package-directory>` is trivial but must be unique and should be somewhat descriptive of the scenario.  Each package contains a `scenario` and an `analyzers` subdirectory.  The `scenario` subdirectory contains all models, controllers, simulator interfaces, and data generators supporting the package.  The `analyzers` subdirectory contains the set of all analyzer implementations defined for the package.

### Basic Package Framework
```
<root-package-path>/
|-<package-directory>/
|--scenario/
|--analyzers/
```

### Scenario Directory Framework
```
scenario/
|-CMakeLists.txt
|-<agnostic-controller-implementations>
|-<simulator-interfaces>/
|-models/
|--sdf/
|---<sdf-model-definitions>
|--urdf/
|---<urdf-model-definitions>
```

### Gazebo Simulator Interface Framework
For a Gazebo supported package, the `<simulator-interfaces>` directory is named `gazebo`.  This directory contains...
```
scenario/
|-gazebo/
|--CMakeLists.txt
|--reveal.world
|--gazebo.world
|--manifest.xml
|--<gazebo-model-plugins>
```

### Analyzer Framework
```
analyzers/
|-<analyzer-directory>/
|-CMakeLists.txt
|-<analyzer-implementation>
```

### Comprehensive Framework
```
<root-package-path>
|-<package-directory>/
|--scenario/
|---CMakeLists.txt
|---<controller-implementations>
|---gazebo/
|----CMakeLists.txt
|----reveal.world
|----gazebo.world
|----manifest.xml
|----<model-plugin-definitions>
|---models/
|----sdf/
|-----<sdf-model-definitions>
|----urdf/
|-----<urdf-model-definitions>
|--analyzers/
|---<analyzer-directory>/
|----CMakeLists.txt
|----<analyzer-implementation>
```

Within a package directory, there are two folders, **scenario** and **analyzers**.  The scenario directory contains all the configuration files necessary to support running the scenario in simulation while the analyzers directory contains the analyzers defined for a given scenario.

## Scenario Files
The structure of the scenario directory allows for the future addition of interfaces to other simulators.  A typical scenario with Gazebo support has the following directory structure:
```
build  CMakeLists.txt  controller.h  data  gazebo  models
```
Any controllers for the scenario are implemented in the scenario root directory so that other simulators can easily locate and reference the same codebase.  In the pendulum example, **controller.h** contains the controller implementation.

The models directory contains the model definitions for the simulation.  The models directory is itself subdivided into **sdf** and **urdf** directories where model definitions in those formats are stored in respective directories.  *Currently, sdf is the assumed model specification but urdf has been tested and can be easily supported*.  It is recommended that models defined for Reveal should be prefixed by a reveal label so as to eliminate any confusion for simulators between common models and reveal models.

The data directory is optional and reserves a location to develop any source intended to generate scenario data using a principled approach rather than by acquiring data directly from simulation or by real-world experimentation.  To gather data from real-world experimental data or from simulation, a Reveal import utility is available.

Reveal uses cmake to build scenarios on demand.  The CMakeLists.txt in the scenario directory primarily copies configurations into the build directory and directs the build system to relevant simulator interface directories.  

The build directory is optional but is recommended as a means of testing the scenario.  Reveal automatically builds packages out of source, so it is advised to never build in the source directory.

The contents of the simulator specific implementation will vary from simulator to simulator.  For the pendulum scenario, the gazebo directory contains the following files:
```
CMakeLists.txt  gazebo.world  manifest.xml  plugin.cpp  reveal.world
```
**CMakeLists.txt**, **reveal.world**, and **manifest.xml** are required while all other files will vary depending on implementation.

## Analyzer Files

# Next
Continue with [Developing a Controller](Developing-a-Controller).

# The Scenario
This scenario describes a simple pendulum acting under the influence of gravity with no control input.  The pendulum has a frictionless pivot, a massless rod and a massive bob.  The pendulum will start at a pivot angle offset from any equilibrium positions and as the scenario evolves the pendulum should oscillate back and forth subject only to the force of gravity.  


