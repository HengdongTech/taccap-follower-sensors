from setuptools import setup

package_name = "skye_umi_client"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="nvidia",
    maintainer_email="nvidia@example.com",
    description="Run a policy trained on Xense UMI data on Gento Skye. This version only does a dry run.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "dry_run = skye_umi_client.dry_run_node:main",
            "check_reachability = skye_umi_client.check_reachability:main",
        ],
    },
)
