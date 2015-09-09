The following tutorial focuses on creating a new Reveal *package* or *scenario* with support for simulating the scenario in Gazebo.  The tutorial will describe the package structure as well as the processes of defining a scenario, implementing controllers and analyzers, and importing data into the Reveal database.

# Reveal Packages

Reveal scenarios are encapsulated in individual *packages*.  A Reveal package consists of the scenario definition, a set of simulator agnostic controllers, simulator specific interfaces bridging the agnositic controllers, and a set of analyzers designed to objectively assess simulation performance for the associated scenario.  A scenario also requires a set of baseline model data to be used for comparative performance assessment.

# Package Directory Structure

The following section will describe the directory structure of a package.  There are certain files and paths that are required for the package structure and others that are up to the package developer.  Locations that are required will be noted in detail.  In the file system frameworks presented below, vertical bars, *i.e.* `|`, denote a file or directory is a child of the parent listed at the top of skeleton, dashes, *i.e.* `-`, demark the level of nesting within a parent directory, directories will be denoted with a trailing slash, *i.e.* `/`, to more easily distinguish them from files, and angle brackets, *i.e.* `<some label>` denotes a definable or predefined name depending on the context provided by the corresponding description.

### Basic Package Framework
A package is maintained in a directory structure relative to the REVEAL_PACKAGES_PATH [environment variable](Home#environmental-configuration) which will be denoted as `<root-package-path>` in the following skeletons.  Each package resides in its own subdirectory of the `<root-package-path>` and will be denoted as `<package-directory>`.  The name of the `<package-directory>` is trivial but must be unique and should be somewhat descriptive of the scenario.  Each package contains a `scenario` and an `analyzers` subdirectory.  The `scenario` subdirectory contains all models, controllers, simulator interfaces, and data generators supporting the execution of the package in simulation.  The `analyzers` subdirectory contains the set of all analyzer implementations defined for the package.

```
<root-package-path>/
|-<package-directory>/
|--scenario/
|--analyzers/
```

### Scenario Directory Framework
As stated above, the scenario subdirectory contains all the models, controllers, simulator interfaces, and data generators required to execute the simulation in Reveal and also contains the necessary configuration files to build the appropriate simulator-scenario interface at run time.  In the root of the scenario subdirectory there must be `CMakeLists.txt`, the agnostic controller implementation source code, a models subdirectory, and the set of simulation specific controller interfaces necessary to link the appropriate agnostic controller implementation to the simulator specific framework.  Other subdirectories and files may also be written to this directory for various utilities, but these frameworks will vary across implementations.

```
scenario/
|-CMakeLists.txt
|-<agnostic-controller-implementations>
|-models/
|--sdf/
|---<sdf-model-definitions>
|--urdf/
|---<urdf-model-definitions>
|-<simulator-interfaces>/
```

Reveal uses `cmake` to build scenarios on demand.  The `CMakeLists.txt` in the scenario directory primarily copies configurations into the build directory and redirects the build system to an appropriate simulator interface on demand during run time building.  

All controllers are implemented such that they contain no references to simulator specific types or objects.  This is to ensure that a package developer does not erroneously reinterpret controller implementations, that the same control code is executed on all simulators for a given simulation, and that evaluations share a common basis.  In the skeleton listing above the set of all individual controller implentations is denoted by `<agnostic-controller-implementations>`.  There may be open parameters for a given controller that may be subject to tuning, so which should be externalized variables in the controller and set by the simulator-scenario interface.  The interface to control code is handled through maps that associate joint names as defined in the model configurations with corresponding state input and control output values.  By conforming to this requirement, a controller need not have any knowledge of the simulator utilizing it.  The controllers are placed into the scenario directory so as to be shared by all simulator-scenario interfaces.

The `models` directory contains the model definitions for the scenario.  The `models` directory is contains `sdf` and `urdf` directories where model definitions matching the respective formats are stored in their corresponding directories.  *Currently, **sdf** is the assumed model specification.  urdf has been tested and can be easily supported if the limitations of the urdf format in simulation are resolved in the future*.  It is recommended that models defined for Reveal be prefixed by a `reveal` label so as to eliminate any name conflicts for simulators between models provided by their distributions and models in the packages.


TODO document `<simulator-interfaces>`


//--
The data directory is optional and reserves a location to develop any source intended to generate scenario data using a principled approach rather than by acquiring data directly from simulation or by real-world experimentation.  To gather data from real-world experimental data or from simulation, a Reveal import utility is available.

Reveal uses cmake to build scenarios on demand.  The CMakeLists.txt in the scenario directory primarily copies configurations into the build directory and directs the build system to relevant simulator interface directories.  

The build directory is optional but is recommended as a means of testing the scenario.  Reveal automatically builds packages out of source, so it is advised to never build in the source directory.

The contents of the simulator specific implementation will vary from simulator to simulator.  For the pendulum scenario, the gazebo directory contains the following files:
```
CMakeLists.txt  gazebo.world  manifest.xml  plugin.cpp  reveal.world
```
**CMakeLists.txt**, **reveal.world**, and **manifest.xml** are required while all other files will vary depending on implementation.

The scenario directory structure allows for the future addition of interfaces to other simulators.
//==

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

## Analyzer Files

# Next
Continue with [Developing a Controller](Developing-a-Controller).

# The Scenario
This scenario describes a simple pendulum acting under the influence of gravity with no control input.  The pendulum has a frictionless pivot, a massless rod and a massive bob.  The pendulum will start at a pivot angle offset from any equilibrium positions and as the scenario evolves the pendulum should oscillate back and forth subject only to the force of gravity.  


