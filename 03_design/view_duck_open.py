"""The duck with its shells off: frames, servos, battery and electronics where they sit. Display only."""

from cadbuildr.foundation import show

import duck_src  # noqa: F401  (src/ on sys.path for the Hub viewer)

from open_duck.views import open_duck

assembly = open_duck("view_duck_open")

if __name__ == "__main__":
    show(assembly)
