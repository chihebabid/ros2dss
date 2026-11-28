# Published by every node on dss/info once the DSS is built
uint32 id                       # Index of the module
uint32 modules                  # Number of modules
string[] places                 # Places of the module (resolution of the atomic propositions)
string[] transitions            # Transitions of the module
string[] cyclic_sccs            # Its SCCs, among the components of the names of its metastates, whose local graph has
                                # a cycle of local transitions: the metastates of the module named with such a component
                                # can loop forever
