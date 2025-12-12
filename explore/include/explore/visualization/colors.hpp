// //
// Created by wavem on 25. 5. 1.
//

#include <std_msgs/msg/color_rgba.hpp>

namespace explore {
    static std_msgs::msg::ColorRGBA make(float r, float g, float b, float a) {
        std_msgs::msg::ColorRGBA color;
        color.r = r;
        color.g = g;
        color.b = b;
        color.a = a;
        return color;
    }

    static std_msgs::msg::ColorRGBA RED = make(1.0f, 0.0f, 0.0f, 1.0f);
    static std_msgs::msg::ColorRGBA GREEN = make(0.0f, 1.0f, 0.0f, 1.0f);
    static std_msgs::msg::ColorRGBA BLUE = make(0.0f, 0.0f, 1.0f, 1.0f);
    static std_msgs::msg::ColorRGBA YELLOW = make(1.0f, 1.0f, 0.0f, 1.0f);
    static std_msgs::msg::ColorRGBA GRAY = make(0.5f, 0.5f, 0.5f, 1.0f);
    static std_msgs::msg::ColorRGBA WHITE = make(1.0f, 1.0f, 1.0f, 1.0f);
    static std_msgs::msg::ColorRGBA BLACK = make(0.0f, 0.0f, 0.0f, 1.0f);
    static std_msgs::msg::ColorRGBA CLEAR = make(0.0f, 0.0f, 0.0f, 0.0f);
}
