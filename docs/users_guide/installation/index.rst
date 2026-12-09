Installation
============

There are several options for installing GEOUNED package.
The installation selected has implications for how you run GEOUNED Python scripts.
Currently the Mamba / Conda install is the recommended method.
The main complication when installing GEOUNED is integration between its CAD kernel dependency and the users system Python: GEOUNED calls OpenCASCADE Technology (OCCT) through one of two Python bindings, OCP or pythonocc-core, neither of which is available on PyPI.
Mamba / Conda provides a connection between that CAD kernel's Python library and your system Python.
GEOUNED selects which of the two bindings to use via the ``GEOUNED_CAD_ENGINE`` environment variable (``"ocp"`` by default, or ``"occ"`` for pythonocc-core) -- see :ref:`cad-engines` in the developer guide for details.


.. toctree::
   :maxdepth: 1

   install_linux
   install_windows