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

To make a Reveal compatible world-definition file, copy the **gazebo.world** file to another file named **reveal.world** and add an additional reference to the Reveal monitor plugin within the world element.  The Reveal monitor should be provided with the models *in a comma separated list* that will be manipulated and recorded by Reveal.  It is not necessary to understand how the monitor works for scenario development beyond providing the relevant models.  *For Gazebo, the reveal.world file drives the simulation, so it must be present for a scenario to operate properly*.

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
# Data Development
Data can be inserted into the Reveal database using two methods, import and direct insertion.  Direct insertion is only possible if the data generator itself is run on the database host system which is not always feasible.  Import allows data to be inserted into the database from a variety of sources given that the data is structured is the prescribed format.

## Import/Export files


## Data Generator Example
The following example demonstrates generating data for Reveal from a principled approach using the export and import operations.  For a direct insert approach rfer to the implementation in the repository. 

The data generator uses Ordinary Differential Equations (ODEs) to model the motion of a pendulum when acted on by only the force of gravity.  Integration of the ODEs is executed by the boost numerics odeint library.  The example in the repository supports usage of either the Runge-Kutta or Euler integrators; however, the following example will only present usage of the Runge-Kutta integrator.  

There has been a relatively recent increment of odeint versioning which regretably resulted in a significant change in the odeint interfaces.  The example in the repository supports either interface, but the following example will demonstrate only the version 2 interfaces.

### ODE definition
```
#include <vector>
#include <boost/numeric/odeint.hpp>
#include <boost/shared_ptr.hpp>

//----------------------------------------------------------------------------
// Type definitons

class pendulum_c;
typedef boost::shared_ptr<pendulum_c> pendulum_ptr;
typedef std::vector< double > state_t;

#ifdef ODEINT_RUNGEKUTTA_STEPPER
#ifdef ODEINT_V1
typedef boost::numeric::odeint::stepper_rk78_fehlberg< state_t, double > stepper_t;
#elif defined( ODEINT_V2 )
typedef boost::numeric::odeint::controlled_runge_kutta< boost::numeric::odeint::runge_kutta_cash_karp54< state_t > > stepper_t;
#endif // ODEINT_VERSION

#elif defined( ODEINT_EULER_STEPPER)
#ifdef ODEINT_V1
typedef boost::numeric::odeint::stepper_euler< state_t, double > stepper_t;
#elif defined( ODEINT_V2 )
typedef boost::numeric::odeint::euler< state_t, double, state_t, double > stepper_t;
#endif // ODEINT_VERSION
#endif // ODEINT_STEPPER

//----------------------------------------------------------------------------
class pendulum_c {
private:
  double _l;    //< the length of the pendulum arm
public:
  double q;     //< to store the joint angle of the pivot joint
  double dq;    //< to store the joint velocity of the pivot joint

  /// Parameterized constructor
  /// @param l the length of the pendulum arm
  /// @param q_0 the initial joint angle of the pivot joint
  /// @param dq_0 the initial joint velocity of the pivot joint
  pendulum_c( double l, double q_0, double dq_0 ) {
    _l = l;
    q = q_0;
    dq = dq_0;
  }

  /// The pendulum's ode computation.  Interface for odeint integrators
  /// @param[in] x_0 the state before integration where x_0[0] is position and
  ///            x_0[1] is velocity
  /// @param[out] x_1 the state after integration where x_1[0] is position and 
  ///            x_1[1] is velocity
  /// @param[in] t the virtual time of the integration step
  void operator()( const state_t& x_0, state_t& x_1, const double t ) {
    x_1[0] = x_0[1];
    x_1[1] = -9.8 / _l * sin( x_0[0] );
  }
};
```

### Generator Implementation
```
#define ODEINT_V2                  // odeint versioning
#define ODEINT_RUNGEKUTTA_STEPPER  // which stepper to use
//#define ODEINT_EULER_STEPPER

//----------------------------------------------------------------------------

#include "pendulum.h"

#include <stdio.h>

#include <reveal/core/pointers.h>
#include <reveal/core/system.h>

#include <reveal/core/model.h>
#include <reveal/core/scenario.h>
#include <reveal/core/analyzer.h>
#include <reveal/core/trial.h>
#include <reveal/core/solution.h>

#include <reveal/core/exporter.h>

#ifdef DB_DIRECT_INSERT
#ifndef _REVEAL_SERVER_SERVER_H_
#define _REVEAL_SERVER_SERVER_H_
#endif // _REVEAL_SERVER_SERVER_H_
#include <reveal/db/database.h>
#endif  // DB_DIRECT_INSERT

//----------------------------------------------------------------------------
// Constants
#define PI 3.14159265359

//----------------------------------------------------------------------------
// Scenario Defintion Values
double _sample_rate = 0.001;
double _start_time = 0.0;
double _end_time = 10.0;

//----------------------------------------------------------------------------
// Initial state
#define PENDULUM_LENGTH    1.0
#define INITIAL_q          PI / 2.0
#define INITIAL_dq         0.0

//----------------------------------------------------------------------------
// Variables
pendulum_ptr _pendulum;                //< the pendulum ODEs

#if defined( ODEINT_V1 )
stepper_t _stepper;                    //< odeint version 1 stepper structure
#endif

Reveal::Core::scenario_ptr _scenario;  //< scenario definition
Reveal::Core::analyzer_ptr _analyzer;  //< analyzer definition

/// exporter writes all scenario data to a compatible Reveal import format
Reveal::Core::exporter_c _exporter;    

#ifdef DB_DIRECT_INSERT
boost::shared_ptr<Reveal::DB::database_c> _db;  //< the local reveal database
#endif // DB_DIRECT_INSERT

/// Accurate time spec to correct error from inaccurate floating point addition
long _sec;      //< seconds portion of current time
long _nsec;     //< nanoseconds portion of current time

//----------------------------------------------------------------------------
/// Reads the currently stored time and returns as a floating point value
/// @return the current time in a double format
double get_time( void ) {
  return (double)_sec + ((double)_nsec / (double)1E9);
}

//----------------------------------------------------------------------------
/// Converts the floating point time step into a more accurate representation,
/// updates the stored time based on the time step, returns the current time
/// @param dt the time step to add to the currently stored time
double update_time( double dt ) {
  // split the time differentials into whole seconds and whole nanoseconds
  double dt_sec = floor( dt );
  double dt_nsec = dt - dt_sec;

  // convert the floating point time differentials to long differentials
  long nsec_step = (long) (dt_nsec * 1E9);
  long sec_step = (long) dt_sec;

  // increment the stored time using the long differentials
  _nsec += nsec_step;
  _sec += sec_step;

  // if nanoseconds has accrued a second through increment, correct the values
  if( _nsec > 1E9 ) { 
    _nsec -= 1E9;
    _sec += 1;
  }

  // get the newly updated time and return it as a floating point value
  return get_time();
}

//----------------------------------------------------------------------------
/// Creates a fixed base link reference
/// @return a Reveal link defining the fixed base link state in the world frame
Reveal::Core::link_ptr base_link( void ) {
  // base is positoned at 0,0,0 and rotated 90 degrees to compensate for model
  // definition in sdf.  The link is fixed to the world and cannot move.

  // create the link object
  Reveal::Core::link_ptr base( new Reveal::Core::link_c( "base_link" ) );

  // set the link state relative to the world frame
  base->state.linear_x( 0.0 );
  base->state.linear_y( 0.0 );
  base->state.linear_z( 0.0 );
  base->state.angular_x( PI / 4 );
  base->state.angular_y( 0.0 );
  base->state.angular_z( 0.0 );
  base->state.angular_w( PI / 4 );
  base->state.linear_dx( 0.0 );
  base->state.linear_dy( 0.0 );
  base->state.linear_dz( 0.0 );
  base->state.angular_dx( 0.0 );
  base->state.angular_dy( 0.0 );
  base->state.angular_dz( 0.0 );

  // return the link object
  return base;
}

//----------------------------------------------------------------------------
/// Creates a joint for the pivot
/// @return a Reveal joint defining the current state of the pivot joint
Reveal::Core::joint_ptr pivot_joint( void ) {
  // pivot rotates based on the current ode computation.  reads the ode state
  // and writes that state into a reveal joint

  // create the joint object
  Reveal::Core::joint_ptr pivot( new Reveal::Core::joint_c( "pivot_joint" ) );

  // define the number of state and controls needed for this joint
  pivot->state.resize( 1 );          // joint has 1 DOF
  pivot->control.resize( 0 );        // joint uses no controls

  // Note: the model is rotated 90 degrees in the scenario world frame from 
  // its model frame so the state is adjusted accordingly
  pivot->state.q( 0, _pendulum->q - PI/2.0 );  // set position
  pivot->state.dq( 0, _pendulum->dq );         // set velocity

  // return the joint object
  return pivot;
}

//----------------------------------------------------------------------------
/// Creates a scenario definition
/// @return the scenario definition for the pendulum scenario
Reveal::Core::scenario_ptr define_scenario( void ) {

  // create the scenario object
  Reveal::Core::scenario_ptr scenario( new Reveal::Core::scenario_c() );

  // set the scenario parameters
  scenario->id = generate_uuid();
  scenario->package_id = "pendulum";
  scenario->description = "a pendulum acting under gravity alone";
  scenario->sample_rate = _sample_rate;
  scenario->sample_start_time = _start_time;
  scenario->sample_end_time = _end_time;

  // return the scenario object
  return scenario;
}

//----------------------------------------------------------------------------
/// Creates an analyzer definition
/// @return the analyzer definition for the pendulum scenario
Reveal::Core::analyzer_ptr define_analyzer( Reveal::Core::scenario_ptr scenario ) {

  // create the analyzer object
  Reveal::Core::analyzer_ptr analyzer( new Reveal::Core::analyzer_c() );

  // set the analyzer parameters
  analyzer->scenario_id = scenario->id;
  analyzer->source_path = "pendulum/analyzers/pivot_angle";
  analyzer->build_path = "pendulum/analyzers/pivot_angle/build";
  analyzer->build_target = "libanalyzer.so";
  analyzer->type = Reveal::Core::analyzer_c::PLUGIN;

  // define the keys and user friendly labels for the analysis
  analyzer->keys.push_back( "t" );
  analyzer->labels.push_back( "Virtual time (s)" );

  analyzer->keys.push_back( "delta" );
  analyzer->labels.push_back( "Joint angle error" );

  // return the analyzer object
  return analyzer;
}

//----------------------------------------------------------------------------
/// Creates a trial definition
/// @param scenario the scenario definition who will own this trial
/// @param t the time of the trial
/// @return the trial definition generated for the current time
Reveal::Core::trial_ptr define_trial( Reveal::Core::scenario_ptr scenario, double t ) {

  // create the trial object
  Reveal::Core::trial_ptr trial( new Reveal::Core::trial_c() );

  // set the trial parameters
  trial->scenario_id = scenario->id;
  trial->t = t;

  // define all the models for this trial
  Reveal::Core::model_ptr model( new Reveal::Core::model_c( "pendulum" ) );

  model->insert( base_link() );
  model->insert( pivot_joint() );

  trial->models.push_back( model );

  // return the trial object
  return trial;
}

//----------------------------------------------------------------------------
/// Creates a model solution definition
/// @param scenario the scenario definition who will own this solution
/// @param t the time of the solution
/// @return the model solution definition generated for the current time
Reveal::Core::solution_ptr define_solution( Reveal::Core::scenario_ptr scenario, double t ) {

  // create the model solution object
  Reveal::Core::solution_ptr solution( new Reveal::Core::solution_c( Reveal::Core::solution_c::MODEL ) );

  // set the solution parameters
  solution->scenario_id = scenario->id;
  solution->t = t;

  // define all the models for this solution
  Reveal::Core::model_ptr model( new Reveal::Core::model_c( "pendulum" ) );

  model->insert( base_link() );
  model->insert( pivot_joint() );

  solution->models.push_back( model );

  // return the solution object
  return solution;
}

//----------------------------------------------------------------------------
/// Initializes all objects necessary to generate data
/// @return returns true if data generation is ready to proceed OR false if 
///         the operation fails for any reason
bool init( void ) {

  // create the pendulum
  double l = PENDULUM_LENGTH;
  double q_0 = INITIAL_q;
  double dq_0 = INITIAL_dq;
  _pendulum = pendulum_ptr( new pendulum_c( l, q_0, dq_0 ) );

  // intialize time which internally maintained as longs for accuracy
  _sec = 0;
  _nsec = 0;

#if defined( ODEINT_V1 )
  // initialize integrators
  // ODEINT_V1 requires the integrator to be setup before use
  state_t x( 2 );
  _stepper.adjust_size( x );
#endif

  // get the scenario and analyzer definitions
  _scenario = define_scenario();
  _analyzer = define_analyzer( _scenario );

#ifdef DB_DIRECT_INSERT
  // if the data is being directly inserted into the database, open the db
  _db = boost::shared_ptr<Reveal::DB::database_c>( new Reveal::DB::database_c() );
  if( !_db->open() ) {
    printf( "ERROR: failed to open database\n" );
    return false;
  }

  // then insert the scenario and analyzer records
  if( _db->insert( _scenario ) != Reveal::DB::database_c::ERROR_NONE ) {
    printf( "ERROR: failed to insert scenario into database\n" );
    _db->close();
    return false;
  }
  if( _db->insert( _analyzer ) != Reveal::DB::database_c::ERROR_NONE ) {
    printf( "ERROR: failed to insert analyzer into database\n" );
    _db->close();
    // Note: if this fails, scenario transaction is not rolled back
    return false;
  }
#endif // DB_DIRECT_INSERT

  return true;
}

//----------------------------------------------------------------------------
/// Cleans up all components that expect a clean exit
void shutdown( void ) {
#ifdef DB_DIRECT_INSERT
  // close the database
  _db->close();
#endif // DB_DIRECT_INSERT
}

//----------------------------------------------------------------------------
/// Integrates the pendulum forward and updates subsequent state
/// @param[in] dt the integration step size
/// @param[in] t0 the time preceding integration
/// @param[out] t1 the time after integration has completed
void step( double dt, double t0, double& t1 ) {
  state_t x( 2 );             // odeint compatible state vector

  // update the state vector with current state
  x[0] = _pendulum->q;
  x[1] = _pendulum->dq;

  // compute the end time t1
  t1 = t0 + dt;

  // integrate
#if defined( ODEINT_V1 )
  _stepper.do_step( *_pendulum.get(), x, t0, dt );
#elif defined( ODEINT_V2 )
  boost::numeric::odeint::integrate_adaptive( stepper_t(), *_pendulum.get(), x, t0, t1, dt );
#endif

  // update the pendulum state data structure from the odeint computed state
  _pendulum->q = x[0];
  _pendulum->dq = x[1];
}

//----------------------------------------------------------------------------
/// The generator application produces a set of Reveal import compatible files
/// defining the pendulum scenario for a pendulum acting under gravity with no
/// control inputs.  The pendulum is started at an angle orthogonal to the 
/// equilibrium axis and oscillates back and forth for a number of seconds.
int main( void ) {

  double t, tf, dt;                    // time variables
  Reveal::Core::trial_ptr trial;       // the current trial definition
  Reveal::Core::solution_ptr solution; // the current solution definition

  // initialize all components that support the generator
  if( !init() ) {
    printf( "ERROR: Initialization failed.\nExiting\n" );
    shutdown();
    return 1;
  }

  // initialize local time variables
  t = _start_time;
  dt = _sample_rate;

  // compute initial state; also acts as a solution prototype
  Reveal::Core::solution_ptr initial_state = define_solution( _scenario, t );

  // get a prototype for the trial; solution prototype is initial_state
  trial = define_trial( _scenario, t );
 
  // export the scenario framework.
  // Note: the trial and initial_state content is not actually written, but 
  // the structure of all models contained in them is used to map fields to
  // joint and link ids when actual data is available
  bool result = _exporter.write( _scenario, _analyzer, initial_state, trial );
  if( !result ) {
    printf( "ERROR: Failed to write export framework.\nExiting\n" );
    shutdown();
    return 2; 
  }

  // write initial state
  _exporter.write( initial_state );
#ifdef DB_DIRECT_INSERT
  _db->insert( initial_state );
#endif // DB_DIRECT_INSERT

  // simulate until the end time is reached
  while( t <= _end_time ) {

    // define the trial for the current time
    trial = define_trial( _scenario, t );

    // integrate the pendulum state forward an amount of time dt beginning at
    // time t.  tf is computed (and not necessary to this implementation)
    step( dt, t, tf );

    // update time using a more accurate time method rather than relying on tf
    t = update_time( dt );

    // define the solution for time t (now corresponds to time tf)
    solution = define_solution( _scenario, t );

    // write the trial and solution
    _exporter.write( trial );
    _exporter.write( solution );
#ifdef DB_DIRECT_INSERT
    _db->insert( trial );
    _db->insert( solution );
#endif // DB_DIRECT_INSERT

    // output the state for debugging
    std::cout << t << " " << _pendulum->q << " " << _pendulum->dq << std::endl;
  }

#ifdef DB_DIRECT_INSERT
  /// clean up
  _db->close();
#endif // DB_DIRECT_INSERT

  // report success and exit cleanly
  printf( "Data generation succeeded\n" );
  shutdown();
  return 0;
}

//-----------------------------------------------------------------------------
```
