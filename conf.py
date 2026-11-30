# Configuration file for the Sphinx documentation builder.
# https://www.sphinx-doc.org/en/master/usage/configuration.html

# -- Project information -----------------------------------------------------

project = 'Motion Lab ROS 2 Bridge'
copyright = '2026, UiA Motion Lab'
author = 'Tobias Brand'
release = '0.2.0'

# -- General configuration ---------------------------------------------------

extensions = []

templates_path = ['_templates']

# Only the documentation is parsed; the ROS 2 workspace and the deploy files are code.
exclude_patterns = ['_build', 'public', 'ros2_ws', 'deploy', 'README.md', 'Thumbs.db', '.DS_Store']

# -- Options for HTML output -------------------------------------------------

html_theme = 'sphinx_rtd_theme'
html_static_path = ['_static']
html_theme_options = {
    'navigation_depth': 3,
}
