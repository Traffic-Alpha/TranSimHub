.. _install:

TranSimHub Installation
============================

Install via GitHub
--------------------------

You can install `TranSimHub` by cloning the GitHub repository. Follow these steps:

1. Clone the GitHub repository:

   .. code-block:: bash

      git clone https://github.com/Traffic-Alpha/TranSimHub.git
      cd TranSimHub

2. Install using pip:

   .. code-block:: bash

      pip install -e .

After the installation is complete, you can use the following Python command to check if TranSimHub is installed and view its version:

.. code-block:: python

   import tshub
   print(tshub.__version__)

Development
-------------------------

Use Python 3.12. Install ``dev`` for tests, static checks and Sphinx.

.. code-block:: bash

   python -m pip install -e ".[dev]"
