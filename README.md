# ros2dss
A tool for the verification of a distributed system modelled by a modular Petri net, based on ROS 2. It is the
distributed (ROS 2) version of [DSS-Checker](https://github.com/chihebabid/DSS-Checker).

Each module (robot) is handled by its own ROS 2 node. The nodes cooperate to build the distributed state space (DSS):
each node builds the *local graph* of its module — its metastates, their SCCs and their synchronisation arcs — which
allows it to check the LTL\X properties of its module without exploring the state spaces of the other modules.

## Installation

Clone the repository into your ROS 2 workspace and build:

```bash
cd ~/ros2_ws/src
git clone https://github.com/chihebabid/ros2dss.git ros2dss_project
cd ~/ros2_ws
colcon build --packages-select ros2dss_project
```

LTL model checking requires [Spot](https://spot.lre.epita.fr) (`libspot` and `libbddx`, e.g. the `libspot-dev`
package). Without Spot, ros2dss still builds the DSS, and a warning is printed by CMake.

## Usage

```bash
ros2 launch ros2dss_project launch.py files:=<file1,file2,...> [enable_reduction:=true] [formulas:=<file.ltl>] [fairness:=true] [quit:=false] [dot_output:=true]
```

Parameters:

- `files`: the Petri net files of the modules, one per module. A ROS 2 node is created for each one to build the
  state space of its module. The node of module 1 is the master: it drives the construction.
- `enable_reduction`: `true` to reduce the metastates by bisimulation (`-r` flag; default `false`).
- `formulas`: file of LTL\X properties, one formula per line (lines starting with `#` are ignored). They are sent to
  the nodes by `ros2dss_checker` once the DSS is built (see [Checking properties](#checking-properties)). Without
  `formulas`, the nodes build the DSS, then wait for properties until the command `QUIT`.
- `fairness`: `true` to check the properties under fairness (default `false`).
- `quit`: with `formulas`, `false` to keep the nodes running once the properties are checked (default `true`: the
  checker sends `QUIT`).
- `dot_output`: `true` for every node to save the graph of its module in `<its file>.dot` (`--dot-output` flag).
- `include_models`: `true` to look for the files in the installed `models` directory. A file that does not exist as
  given is looked for there anyway.

A node can also be started directly: `ros2 run ros2dss_project ros2dss <file.pn> [-r] [--dot-output]`.

### Checking properties

Once the DSS is built and finalised, every node offers the service `dss/module_<id>/check_property`
(`srv/CheckProperty.srv`): it checks an LTL\X formula on the state space of its module and returns the verdict
(`VERIFIED`, `VIOLATED`, or `ERROR` with a reason), the size of the Büchi automaton and the verification time. The
nodes keep running, without using the CPU, until they receive the command `QUIT` on `dss/command`.

`ros2dss_checker` checks the properties of a file:

```bash
ros2 run ros2dss_project ros2dss_checker <file.ltl> [--fairness] [--quit] [--timeout <s>]
```

It learns the places and transitions of every module from `dss/info`, sends each property to the node of the first
module having all its atomic propositions (as DSS-Checker does; the modules check their properties in parallel), and
prints the verdicts and times. It waits for the nodes (up to `--timeout`, 600 s by default), so it can be started
together with them. With `--quit`, it then sends `QUIT` to the nodes. It can be run several times on the same nodes,
and `ros2 run ros2dss_project ros2dss_checker --quit` alone only stops them. `QUIT` can also be sent by hand:

```bash
ros2 topic pub --once --qos-durability transient_local --qos-reliability reliable /dss/command ros2dss_project/msg/Command "{cmd: QUIT}"
```

A single property can be checked with `ros2 service call`:

```bash
ros2 service call /dss/module_0/check_property ros2dss_project/srv/CheckProperty "{formula: '[](client_idle_1 <= 3)', fairness: false}"
```

### Rendering the graphs

With `--dot-output` (`dot_output:=true`), each node writes the graph of its module, once finalised (reduced if
`-r`), in `<file.pn>.dot`, with the layout of DSS-Checker: a cluster per metastate, labelled by its name and the index
of the module, containing a dashed cluster per SCC (bold green if the SCC is sync-closed) with its markings and the
local arcs; the synchronisation arcs are drawn in red and labelled by the SCC of the module in their source product and
their transition (`-` when the module does not take part in the synchronisation). Render a file with Graphviz:
`dot -Tsvg philo41.pn.dot -o philo41.svg`. Graphviz cannot draw an arc from a metastate to itself, so a reflexive
synchronisation arc is shown through a small label node next to the metastate. The file sets `newrank=true`: without it,
Graphviz 2.43 fails with `trouble in init_rank` on some graphs.

### What every node does

1. **Construction** (driven by the master node, depth-first search on the products of metastates): for each product
   of metastates, every node fires its enabled synchronised transitions from its metastate; a fusion set is enabled if
   all its modules can fire it. Each combination of firings is a synchronisation arc, from a *source product* (one SCC
   per module, `-` for the modules that do not take part in the synchronisation) to the metastates named by the
   product of the reached SCCs. The metastates are named by these products, which identify them across the nodes.
   Once the arcs of a product are added, every node knows the terminal SCCs of the metastates of this name in all the
   modules: it computes the *sync-closed* SCCs of its metastate (a module may stay forever in such an SCC), then
   compacts its arcs (only the SCC of the module is kept from the source products), which keeps the memory low.
2. **Finalisation**: every node publishes on `dss/info` its SCCs whose local graph has a cycle of local transitions.
   Then each node computes, on its own graph:
   - the reduction of its metastates by bisimulation (if enabled);
   - the SCCs where it may wait forever because another module can loop forever.
3. **Model checking**: every node offers its service `dss/module_<id>/check_property`. A property is checked on the
   local graph of its module only; `ros2dss_checker` sends each one to the node of the first module having all its
   atomic propositions, so the nodes check their properties in parallel.

The master node prints the statistics of the DSS (per module and in total) once all the nodes are finalised, then
`DSS ready`. The nodes stop on the command `QUIT`.

### Model checking

The atomic propositions of a formula are transition names (action-based) or conditions on the marking of a place
(state-based): `place op number` with `op` among `== != < <= > >=`, or a bare place name `p` (`p >= 1`). A name
starting with `F`, `G` or `X` must be double-quoted (`"FF1a_1"`), otherwise Spot reads it as an operator.

The properties are checked on the executions of the module (the transitions of the other modules are not seen).
Without fairness, every execution is considered: a module may wait forever while the other modules loop, or
synchronise forever without it. With fairness, a module only stops forever in a sync-closed SCC.

## Petri net files

Each module is described in its own file:

```
Total : 4            # number of modules
Module : 1           # index of the module (from 1)
Places
    Marquage : 1;    # places with 1 token
    Think_1, Fork_1
    Marquage : 0;
    Catch1_1, Catch2_1, Eat_1
End
Transitions
    FF1a_1, FF1b_1, ...
End
Input                # input places of the transitions; [ p - 2 ] for a weight 2
    FF1a_1 [ Think_1 ]
    ...
End
Output
    FF1a_1 [ Catch1_1 ]
    ...
End
Sync                 # transitions of the module fused with the transitions of the same name of other modules
    FF1a_1, FF1a_2, ...
End
```

`scripts/pn_tools.py` (installed in `lib/ros2dss_project`) converts between this format and the DSS-Checker format
(a single file for all the modules):

```bash
pn_tools.py split model.pn output_dir            # DSS-Checker -> one file per module
pn_tools.py merge model.pn module_1.pn module_2.pn ...   # files of the modules -> DSS-Checker
```

## Example

```bash
ros2 launch ros2dss_project launch.py files:=philo4/cfg1/philo41.pn,philo4/cfg1/philo42.pn,philo4/cfg1/philo43.pn,philo4/cfg1/philo44.pn enable_reduction:=true formulas:=philo4/philo4.ltl
```
