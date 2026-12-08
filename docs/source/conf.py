"""Configuração do Sphinx para a documentação técnica do projeto scara-sim."""

import os
import sys

sys.path.insert(0, os.path.abspath("../../src"))

project = "SCARA — Cinemática, Dinâmica, Trajetória e Controle 3D"
author = "Projeto de Robótica"
release = "0.1.0"

extensions = [
    "sphinx.ext.autodoc",
    "sphinx.ext.napoleon",
    "sphinx.ext.mathjax",
    "sphinx.ext.viewcode",
]

# Evita duplicação de campos de dataclasses no Napoleon + Autodoc (0 warnings)
napoleon_use_ivar = True
autodoc_typehints = "description"

# Permite gerar documentação em ambientes headless (ex.: GitHub Actions) sem GPU/GUI
autodoc_mock_imports = ["dearpygui", "serial"]

templates_path = ["_templates"]
exclude_patterns = []

language = "pt_BR"
html_theme = "sphinx_rtd_theme"
html_static_path = ["_static"]
