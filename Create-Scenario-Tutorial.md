# Introduction
The following tutorial focuses on building a new Gazebo based scenario for Reveal.  This scenario describes a simple pendulum acting under the influence of gravity with no control input.  The pendulum has a frictionless pivot, a massless rod and a massive bob.  The pendulum will start at a pivot angle offset from any equilibrium positions and as the scenario evolves the pendulum should oscillate back and forth subject only to the force of gravity.  

Reveal scenarios are encapsulated in *packages*.  A Reveal package consists of the scenario definition, a set of simulator agnostic controllers, simulator specific interfaces for the agnositic controllers, and a set of analyzers designed to objectively assess simulation performance for the associated scenario.

# Package File Structure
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

# Scenario Development

## Scenario Definition
The first step is to develop the scenario definition and models.  The following an example sdf definition for a frictionless pendulum.
```
<?xml version="1.0" ?>
<sdf version='1.5'>
  <model name='pendulum'>
    <link name='base_link'>
      <visual name='base_link_visual'>
        <pose>0 0 0 0 0 0</pose>
        <geometry>
          <sphere>
            <radius>0.05</radius>
          </sphere>
        </geometry>
      </visual>
    </link>
    <link name='arm_link'>
      <pose>0 0 0 0 0 0</pose>
      <visual name='arm_link_visual'>
        <pose>0 0 -0.5 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.025</radius>
            <length>1.0</length>
          </cylinder>
        </geometry>
      </visual>
    </link>
    <joint name='pivot_joint' type='revolute'>
      <child>arm_link</child>
      <parent>base_link</parent>
      <axis>
        <xyz>1 0 0</xyz>
        <limit>
          <lower>-6.28319</lower>
          <upper>6.28319</upper>
        </limit>
        <use_parent_model_frame>1</use_parent_model_frame>
      </axis>
    </joint>
    <link name='bob_link'>
      <pose>0 0 -1.0 0 0 0</pose>
      <inertial>
        <pose>0 0 0 0 0 0</pose>
        <mass>0.1</mass>
        <inertia>
          <ixx>0.0004</ixx>
          <ixy>0</ixy>
          <ixz>0</ixz>
          <iyy>0.0004</iyy>
          <iyz>0</iyz>
          <izz>0.0004</izz>
        </inertia>
      </inertial>
      <visual name='bob_link_visual'>
        <pose>0 0 0 0 0 0</pose>
        <geometry>
          <sphere>
            <radius>0.1</radius>
          </sphere>
        </geometry>
      </visual>
    </link>
    <joint name='arm_bob_weld' type='revolute'>
      <child>bob_link</child>
      <parent>arm_link</parent>
      <axis>
        <xyz>0 1 0</xyz>
        <limit>
          <lower>0</lower>
          <upper>0</upper>
        </limit>
        <use_parent_model_frame>1</use_parent_model_frame>
      </axis>
    </joint>
    <joint name='world_base_weld' type='revolute'>
      <child>base_link</child> 
      <parent>world</parent>
      <axis>
        <xyz>0 0 1</xyz>
        <limit>
          <lower>0</lower>
          <upper>0</upper>
        </limit>
      </axis>
    </joint>
  </model>
</sdf>
```
In addition to model definitions, a world configuration needs to be defined.  It is advised to create two world configuration files, one necessary to interface with Reveal and the other for scenario testing and possibly data generation.  The following is the example **gazebo.world** configuration file for Gazebo only.

```
<?xml version="1.0" ?>
<sdf version="1.5">
  <world name="pendulum-scenario">
    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
      <max_contacts>20</max_contacts>
      <simbody>
        <min_step_size>0.0001</min_step_size>
        <accuracy>0.001</accuracy>
        <max_transient_velocity>0.01</max_transient_velocity>
        <contact>
          <stiffness>1e8</stiffness>
          <dissipation>100</dissipation>
          <plastic_coef_restitution>0.5</plastic_coef_restitution>
          <plastic_impact_velocity>0.5</plastic_impact_velocity>
          <static_friction>100</static_friction>
          <dynamic_friction>100</dynamic_friction>
          <viscous_friction>0</viscous_friction>
          <override_impact_capture_velocity>0.001</override_impact_capture_velocity>
          <override_stiction_transition_velocity>0.001</override_stiction_transition_velocity>
        </contact>
      </simbody>
      <bullet>
        <solver>
          <type>sequential_impulse</type>
          <min_step_size>0.0001</min_step_size>
          <iters>50</iters>
          <sor>1.3</sor>
        </solver>
        <constraints>
          <cfm>0.0</cfm>
          <erp>0.2</erp>
          <contact_surface_layer>0.001</contact_surface_layer>
          <split_impulse>1</split_impulse>
          <split_impulse_penetration_threshold>-0.01</split_impulse_penetration_threshold>
        </constraints> 
      </bullet>
      <ode>
        <solver>
          <type>quick</type>
          <min_step_size>0.0001</min_step_size>
          <iters>500</iters>
          <sor>1.0</sor>
        </solver>
        <constraints>
          <cfm>0.0</cfm>
          <erp>0.2</erp>
          <contact_max_correcting_vel>100</contact_max_correcting_vel>
          <contact_surface_layer>0.001</contact_surface_layer>
        </constraints>
      </ode>
    </physics>
    <include>
      <uri>model://sun</uri>
    </include>
    <include>
      <uri>model://reveal_pendulum</uri>
      <pose>0 0 0 1.57079632679 0 0</pose>
      <plugin name='controller' filename='libgz-plugin.so'/>
    </include>
    <gui>
      <camera name='user_camera'>
        <pose>4 0 0 0 0 3.1416</pose>
        <view_controller>orbit</view_controller>
      </camera>
    </gui>
  </world>
</sdf>
```
The world configuration includes references to model definitions and specific settings for the available dynamics engines.

To make a Reveal compatible world-definition file, copy the **gazebo.world** file to another file named **reveal.world** and add an additional reference to the Reveal monitor plugin within the world element.  The Reveal monitor should be provided with the models that will be manipulated and recorded by Reveal.  It is not necessary to understand how the monitor works for scenario development beyond providing the relevant models.  *For Gazebo, the reveal.world file drives the simulation, so it must be present for a scenario to operate properly*.

```
...
    </gui>
    <plugin name="world-plugin" filename="libreveal-gz-monitor.so">
      <models>pendulum</models>
    </plugin>
```

## Controller Development
The controller itself is defined to be simulator independent, so that as new simulators are interfaced with the scenario the controller code can be easily reused.  This helps prevent introducing non-standard approaches by developers adding in support for new simulators.

### Controller Implementation
As stated, the controller implementation is simulator agnostic.  The controller is interfaced using maps.  The map keys coincide with the link and joint names defined in the model definitions.

```
#include <string>
#include <map>

//-----------------------------------------------------------------------------
void get_initial_velocity( std::map<std::string,double>& velocity ) {

  // the starting velocity for the pivot joint is zero
  velocity.insert( std::pair<std::string, double>( "pivot_joint", 0.0 ) );
}

//-----------------------------------------------------------------------------
void get_control( double time, std::map<std::string,double> position, std::map<std::string,double> velocity, std::map<std::string, double>& force ) {

  // this example has no control, so map a null control for the pivot joint
  force.insert( std::pair<std::string,double>("pivot_joint", 0.0) );  
}
```

The **get_initial_velocity(...)** function returns the starting velocities of the system joints through the velocity map parameter.  Joints in the system are mapped using the joint name defined in the model configuration.

The **get_control(...)** function returns the computed controls through the force map parameter given the current virtual time, the current joint positions, and the current joint velocities.  The time parameter is an input value equal to the current virtual time of simulation.  The position parameter is an input map associating all the system joints by joint name to current joint positions.  The velocity parameter is an input map associating all system joints by joint name to current joint velocities.

### Scenario CMake
```
cmake_minimum_required(VERSION 2.8.7)

#------------------------------------------------------------------------------
option( GAZEBO "compile package with Gazebo support" ON )

#------------------------------------------------------------------------------

SET(LIBRARY_OUTPUT_PATH ${PROJECT_BINARY_DIR})
SET(EXECUTABLE_OUTPUT_PATH ${PROJECT_BINARY_DIR})

file( COPY ${CMAKE_CURRENT_SOURCE_DIR}/models DESTINATION ${CMAKE_BINARY_DIR} )

if( GAZEBO )
  add_subdirectory( "gazebo" )
endif()

add_subdirectory( "data" )
```
## Gazebo Implementation
In Gazebo, controllers interact with the simulator through the ModelPlugin interface.  For example, in the above world-definition the pendulum model plugin is compiled into a library named **libgz-plugin.so** which is implemented in **plugin.cpp**.  plugin.cpp is defined in the gazebo directory.  


### Gazebo Plugin
```
#include <gazebo/gazebo.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/common/common.hh>
#include <gazebo/physics/physics.hh>

#include <controller.h>

//-----------------------------------------------------------------------------
namespace gazebo {
//-----------------------------------------------------------------------------

class plugin_c : public ModelPlugin {
private:
  event::ConnectionPtr _preupdateConnection; //< controls applied before update

  physics::WorldPtr _world;  //< to query world state
  physics::ModelPtr _model;  //< to query model state
  physics::JointPtr _pivot;  //< to get state and set controls of pivot joint

public:
  //---------------------------------------------------------------------------
  /// Default constructor
  plugin_c( void ) { }

  //---------------------------------------------------------------------------
  /// Destructor
  virtual ~plugin_c( void ) {
    // unregister the update callback
    event::Events::DisconnectWorldUpdateBegin( _preupdateConnection );
  }

  //---------------------------------------------------------------------------
  /// validates that the scenario loaded matches the references expected and
  /// sets any link and joint references for ease of use later
  /// @return true if validation succeeded OR false if validation failed
  bool validate( void ) {
    // locate the pivot joint in the model
    _pivot = _model->GetJoint( "pivot_joint" );

    // if any of the pointers are nothing then validation fails
    if( !( _world && _model && _pivot ) ) return false;

    // otherwise the configuration is valid
    return true;
  }

  //---------------------------------------------------------------------------
  /// Initializes the controller.  Fulfills the gazebo ModelPlugin interface
  virtual void Load( physics::ModelPtr model, sdf::ElementPtr sdf ) {

    // get model and world references
    _model = model;
    _world = model->GetWorld();

    // validate the configuration
    if( !validate( ) ) {
      std::cerr << "Unable to validate model in plugin" << std::endl;
      std::cerr << "ERROR: Plugin failed to load" << std::endl;
      return;
    }

    // get the starting velocity for the joints from the controller
    std::map<std::string, double> dq;
    get_initial_velocity( dq );
  
    // set the starting velocity for the joints from the controller data
    _pivot->SetVelocity( 0, dq.find("pivot_joint")->second );

    // register the gazebo callback
    _preupdateConnection = event::Events::ConnectWorldUpdateBegin(
      boost::bind( &plugin_c::Preupdate, this ) );

    // -- FIN --
    std::cerr << "controller has initialized" << std::endl;
  }

  //---------------------------------------------------------------------------
  /// Registered as the Gazebo WorldUpdateBegin function for the ModelPlugin.
  /// Gets current state from the updated model, computes controls by calling
  /// the controller, and applies those controls to corresponding joints.
  virtual void Preupdate( ) {

    double t = _world->GetSimTime().Double(); // get the current virtual time 

    std::map<std::string, double> q;          // map for position state
    std::map<std::string, double> dq;         // map for velocity state
    std::map<std::string, double> u;          // map for controls

    // map in the positions relevant to control code
    q.insert( std::pair<std::string,double>("pivot_joint", _pivot->GetAngle(0).Radian() ) );

    // map in the velocities relevant to control code
    dq.insert( std::pair<std::string,double>("pivot_joint", _pivot->GetVelocity(0) ) );

    // let controller compute controls
    get_control( t, q, dq, u );

    // apply the forces
    _pivot->SetForce( 0, u.find("pivot_joint")->second );
  }
};

GZ_REGISTER_MODEL_PLUGIN( plugin_c )

//-----------------------------------------------------------------------------
} // namespace gazebo
//-----------------------------------------------------------------------------
```

## Gazebo CMake
```
cmake_minimum_required(VERSION 2.8.7)

set( COMPONENT_NAME "controller" )
project( "reveal-package-pendulum-gazebo-${COMPONENT_NAME}" )

#------------------------------------------------------------------------------

include_directories( .. )

include( FindPkgConfig )
if( PKG_CONFIG_FOUND )
  pkg_check_modules( GAZEBO REQUIRED gazebo )
endif()
include_directories( ${GAZEBO_INCLUDE_DIRS} )
link_directories( ${GAZEBO_LIBRARY_DIRS} )

#------------------------------------------------------------------------------
set( LIBS 
  ${GAZEBO_LIBRARIES}
) 

#------------------------------------------------------------------------------
add_library( gz-plugin SHARED plugin.cpp )
target_link_libraries( gz-plugin ${LIBS} )

#------------------------------------------------------------------------------
# Copy data files
file( COPY ${CMAKE_CURRENT_SOURCE_DIR}/manifest.xml DESTINATION ${CMAKE_CURRENT_BINARY_DIR} )
file( COPY ${CMAKE_CURRENT_SOURCE_DIR}/gazebo.world DESTINATION ${CMAKE_CURRENT_BINARY_DIR} )
file( COPY ${CMAKE_CURRENT_SOURCE_DIR}/reveal.world DESTINATION ${CMAKE_CURRENT_BINARY_DIR} )
```
## Manifest
The **manifest.xml** file enables the Reveal build system to identify all build products required for a properly functioning scenario.  The following is the manifest for the pendulum scenario:
```
<?xml version="1.0" ?>
<Reveal>
  <Manifest>
    <Gazebo>
      <World file="reveal.world" />
      <Product file="libgz-plugin.so" type="controller" />
    </Gazebo>
  </Manifest>
</Reveal>
```
If multiple libraries are required to execute the scenario, each should be listed individually in its own *Product* element and must include the file tag.

# Analyzer Development
The analyzer is defined so as to be simulator independent.
## Analyzer Implementation
```
#include <stdio.h>
#include <cmath>

#include <reveal/analytics/types.h>
#include <reveal/core/pointers.h>
#include <reveal/core/solution_set.h>
#include <reveal/core/solution.h>
#include <reveal/core/scenario.h>
#include <reveal/core/trial.h>
#include <reveal/core/analyzer.h>

//-----------------------------------------------------------------------------

using namespace Reveal::Analytics;

//-----------------------------------------------------------------------------
/// Locates the pendulum model in the solution
Reveal::Core::model_ptr pendulum_model( Reveal::Core::solution_ptr solution ) {
  Reveal::Core::model_ptr nothing;

  // iterate through the list and return the pendulum model if found
  for( unsigned i = 0; i < solution->models.size(); i++ )
    if( solution->models[i]->id == "pendulum" ) return solution->models[i];

  // otherwise the pendulum was not found, so return the uninitialized reference
  return nothing;
}

//-----------------------------------------------------------------------------
/// Locates the pivot joint in the pendulum model
Reveal::Core::joint_ptr pivot_joint( Reveal::Core::model_ptr model ) {
  Reveal::Core::joint_ptr nothing;

  // if the model is not the pendulum return the uninitialized reference
  if( model->id != "pendulum" ) return nothing;

  // iterate through the list and return the pivot joint if found
  for( unsigned i = 0; i < model->joints.size(); i++ )
    if( model->joints[i]->id == "pivot_joint" ) return model->joints[i];

  // otherwise the joint was not found, so return the uninitialized reference
  return nothing;
}

//-----------------------------------------------------------------------------
extern "C" {
//-----------------------------------------------------------------------------
/// Produces an analysis from a solution set
/// @param input[in] the solution set to analyze
/// @param output[out] the analysis generated
/// @return returns ERROR_NONE if the operation succeeded OR an error code 
///         indicating the type of failure
error_e analyze( Reveal::Core::solution_set_ptr input, Reveal::Core::analysis_ptr& output ) {

  // create a new analysis reference to contain output
  output = Reveal::Core::analysis_ptr( new Reveal::Core::analysis_c( input ) );

  // add the keys defined for this analysis to the output
  output->add_key( "t" );
  output->add_key( "delta" );

  // iterate over all solutions contained in the solution set and analyze each
  for( unsigned i = 0; i < input->solutions.size(); i++ ) {

    // get references to both the user and desired solutions
    Reveal::Core::solution_ptr user_solution = input->solutions[i];
    Reveal::Core::solution_ptr desired_solution = input->models[i];

    // extract the pendulum state from the user and desired solutions
    Reveal::Core::model_ptr user_state = pendulum_model( input->solutions[i] );
    Reveal::Core::model_ptr desired_state = pendulum_model( input->models[i] );

    // get the time of the solution
    double t = user_solution->t;

    // get the pivot joint state for the user and desired solutions
    Reveal::Core::joint_ptr user_pivot = pivot_joint( user_state );
    Reveal::Core::joint_ptr desired_pivot = pivot_joint( desired_state );

    // compute an analysis.  this case is a simple differential between desired 
    // and experimental values recorded in the pivot joint's joint angle
    double delta = fabs( desired_pivot->state.q( 0 ) - user_pivot->state.q( 0 ) );

    // build a list of the analytical values ordered by the keys definition 
    std::vector<double> values;
    values.push_back( t );
    values.push_back( delta );

    // add the list of analytical values to the output
    output->add_row( values );
  }  

  return ERROR_NONE;
}

//-----------------------------------------------------------------------------
} // extern "C"
//-----------------------------------------------------------------------------
```
