.. _install_zh:

TranSimHub 安装
=====================

通过 GitHub 安装
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

您可以通过 GitHub 源码来安装 `TranSimHub`，请按照以下步骤操作：

1. 克隆 GitHub 仓库：

   .. code-block:: bash

      git clone https://github.com/Traffic-Alpha/TranSimHub.git
      cd TranSimHub

2. 使用 pip 安装：

   .. code-block:: bash

      pip install -e .

安装完成后，您可以使用以下Python命令检查TranSimHub是否安装成功，并查看其版本号：

.. code-block:: python

   import tshub
   print(tshub.__version__)

开发环境
--------------------

请使用 Python 3.12。安装 ``dev`` 可运行测试、静态检查和 Sphinx。

.. code-block:: bash

   python -m pip install -e ".[dev]"
