//
// Created by changun on 25. 3. 19.
//

#ifndef ROS_PARAMETER_HPP
#define ROS_PARAMETER_HPP

#define PARAM_AREA_OFFSET "area.offset"
#define PARAM_AREA_WIDTH "area.width"
#define PARAM_AREA_HEIGHT "area.height"
#define PARAM_GOAL_SAFE_DISTANCE "goal.safe_distance"

namespace explore {
    class Parameter final{
        public :
              explicit Parameter()=default;
              virtual ~Parameter()=default;
         double area_offset_;
         double area_width_;
         double area_height_;
         double goal__safe_distance_;
    };
}
#endif //ROS_PARAMETER_HPP
