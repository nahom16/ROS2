import os
from glob import glob

from setuptools import find_packages, setup

package_name = "robo_waiter"

data_files = [
    ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
    ("share/" + package_name, ["package.xml"]),
    (os.path.join("share", package_name, "world"), glob(os.path.join("world/*"))),
    (os.path.join("share", package_name, "resource"), glob(os.path.join("resource/*"))),
    (os.path.join("share", package_name, "launch"), glob(os.path.join("launch/*"))),
    (os.path.join("share", package_name, "maps"), glob(os.path.join("maps/*"))),
]


def package_files(data_files, directory_list):

    paths_dict = {}

    for directory in directory_list:

        for path, directories, filenames in os.walk(directory):

            for filename in filenames:

                file_path = os.path.join(path, filename)
                install_path = os.path.join("share", package_name, path)

                if install_path in paths_dict.keys():
                    paths_dict[install_path].append(file_path)

                else:
                    paths_dict[install_path] = [file_path]

    for key in paths_dict.keys():
        data_files.append((key, paths_dict[key]))

    return data_files


setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=package_files(data_files, ["models/"]),
    package_data={"": ["py.typed"]},
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="nahomts",
    maintainer_email="nahomts@todo.todo",
    description="TODO: Package description",
    license="Apache-2.0",
    extras_require={
        "test": [
            "pytest",
        ],
    },
    entry_points={
        "console_scripts": [
            # Main lifecycle node
            f"robo_waiter = {package_name}.main:main",
            # Interactive keyboard test node
            f"lifecycle_test_node = {package_name}.lifecycle_test_node:main",
            # FindTable node on its own (useful for isolated camera/QR testing)
            f"find_table = {package_name}.find_table:main",
            f"turtle_bridge = {package_name}.turtle_bridge:main",
        ],
    },
)
