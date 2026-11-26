# What a module knows about one of its metastates, sent to the other modules once the DSS is built
string[] name            # Name of the metastate: one SCC name per module
bool local_cycle         # True if it has a cycle of local transitions
