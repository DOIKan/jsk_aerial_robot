cmake_minimum_required(VERSION 2.8.3)

project(prototype_202614)

find_package(catkin REQUIRED)

catkin_package()

find_package(roslaunch)

foreach(dir config launch urdf)
	install(DIRECTORY ${dir}/
		DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/${dir})
endforeach(dir)
install(DIRECTORY "meshes/"
	DESTINATION "${CATKIN_PACKAGE_SHARE_DESTINATION}/meshes")
