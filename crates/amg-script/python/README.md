# amalgam

Headless Python API of Amalgam (S18): open, edit and save `.amg` designs, change parameters,
work with the timeline, read bodies and export meshes.

```python
import amalgam

doc = amalgam.open("bracket.amg")
doc.params["width"].expression = "42 mm"      # one undo entry
for body in doc.bodies:                       # recomputes first
    print(body.name, body.volume, body.bbox)  # mm³, mm
doc.export("bracket.3mf")
doc.save()
```

Units: floats are millimetres, mm², mm³, radians, grams and seconds; strings are expressions
with explicit units (`"30 mm"`, `"width / 2"`). Errors derive from `amalgam.AmalgamError`.
Long operations release the GIL and stop on Ctrl+C (`KeyboardInterrupt`); the document stays
usable.
