# Available exploration policies

## Nearest frontier

Selects the reachable frontier with the shortest navigation path

This is:
$$c^* = \arg\min_{c \in \mathcal{C}} L(c)$$

where $L(c)$ is the path length computed by Nav2.

