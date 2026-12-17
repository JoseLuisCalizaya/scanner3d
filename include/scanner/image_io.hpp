#pragma once

#include <string>
#include <vector>

#include "scanner/types.hpp"

namespace scanner {

GrayImage load_gray_image(const std::string& path);
std::vector<std::string> list_images(const std::string& directory);

}  // namespace scanner
