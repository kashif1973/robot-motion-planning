from setuptools import setup, find_packages

with open("README.md", "r", encoding="utf-8") as fh:
    long_description = fh.read()

with open("requirements.txt", "r", encoding="utf-8") as fh:
    requirements = [line.strip() for line in fh if line.strip()]

setup(
    name="robot-motion-planning",
    version="1.0.2",
    author="Kashif Khalid",
    author_email="kkhalid.pg@smme.edu.pk",
    description="A comprehensive GUI for comparing robot motion planning algorithms",
    long_description=long_description,
    long_description_content_type="text/markdown",
    url="https://github.com/kashif1973/robot-motion-planning",
    packages=find_packages(where="src"),
    package_dir={"": "src"},
    classifiers=[
        "Programming Language :: Python :: 3",
        "License :: OSI Approved :: MIT License",
        "Operating System :: OS Independent",
        "Topic :: Scientific/Engineering :: Artificial Intelligence",
        "Topic :: Scientific/Engineering :: Robotics",
        "Intended Audience :: Science/Research",
    ],
    python_requires=">=3.8",
    install_requires=requirements,
    entry_points={
        "console_scripts": [
            "motion-planning-gui=motion_planning.gui.motion_planning_gui:main",
        ],
    },
    include_package_data=True,
)