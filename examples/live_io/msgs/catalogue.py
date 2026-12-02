"""The message catalogue of the live_io examples (like_keras.catalogue, CONTRACT §15 A61): plain frozen
dataclasses, one per file, registered when this package is imported so a dora node finds them too."""

from like_keras.catalogue import Catalogue, register

messages = register(Catalogue("live_io_examples", version="0.1"))
