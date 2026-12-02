"""The message catalogue of the synced examples (like_keras.catalogue, CONTRACT §15 A61): plain frozen dataclasses,
one per file, each stamped with when the thing it describes happened."""

from like_keras.catalogue import Catalogue, register

messages = register(Catalogue("synced_examples", version="0.1"))
