#ifndef TEXTURE_H
#define TEXTURE_H

#include "perlin.h"
#include "color.h"
#include "rtw_stb_image.h"

#include <algorithm>
#include <cmath>
#include <limits>

class texture {
  public:
    virtual ~texture() = default;

    virtual color value(double u, double v, const point3& p) const = 0;
};

class solid_color : public texture {
  public:
    solid_color(const color& albedo) : albedo(albedo) {}

    solid_color(double red, double green, double blue) : solid_color(color(red,green,blue)) {}

    color value(double u, double v, const point3& p) const override {
        return albedo;
    }

    const color& albedo_value() const { return albedo; }

  private:
    color albedo;
};

class checker_texture : public texture {
  public:
    checker_texture(double scale, shared_ptr<texture> even, shared_ptr<texture> odd)
      : inv_scale(1.0 / scale), even(even), odd(odd) {}

    checker_texture(double scale, const color& c1, const color& c2)
      : checker_texture(scale, make_shared<solid_color>(c1), make_shared<solid_color>(c2)) {}

    color value(double u, double v, const point3& p) const override {
        auto xInteger = checker_cell(p.x());
        auto yInteger = checker_cell(p.y());
        auto zInteger = checker_cell(p.z());

        bool isEven = (xInteger + yInteger + zInteger) % 2 == 0;

        return isEven ? even->value(u, v, p) : odd->value(u, v, p);
    }

    double inverse_scale() const { return inv_scale; }
    const shared_ptr<texture>& even_texture() const { return even; }
    const shared_ptr<texture>& odd_texture() const { return odd; }

  private:
    int checker_cell(double coordinate) const {
        double scaled_coordinate = inv_scale * coordinate;
        const double nearest_integer = std::round(scaled_coordinate);
        const double tolerance = 32.0 * std::numeric_limits<double>::epsilon() *
                                 std::max(1.0, std::abs(scaled_coordinate));
        if (std::abs(scaled_coordinate - nearest_integer) <= tolerance)
            scaled_coordinate = nearest_integer;
        return static_cast<int>(std::floor(scaled_coordinate));
    }

    double inv_scale;
    shared_ptr<texture> even;
    shared_ptr<texture> odd;
};

class image_texture : public texture {
  public:
    image_texture(const char* filename) : image(filename) {}

    color value(double u, double v, const point3& p) const override {
        // If we have no texture data, then return solid cyan as a debugging aid.
        if (image.height() <= 0) return color(0,1,1);

        // Clamp input texture coordinates to [0,1] x [1,0]
        u = interval(0,1).clamp(u);
        v = 1.0 - interval(0,1).clamp(v);  // Flip V to image coordinates

        auto i = int(u * image.width());
        auto j = int(v * image.height());
        auto pixel = image.pixel_data(i,j);

        auto color_scale = 1.0 / 255.0;
        return color(color_scale*pixel[0], color_scale*pixel[1], color_scale*pixel[2]);
    }

    int width() const { return image.width(); }
    int height() const { return image.height(); }
    const unsigned char* pixel_data(int x, int y) const {
        return image.pixel_data(x, y);
    }

  private:
    rtw_image image;
};

class noise_texture : public texture {
  public:
    noise_texture(double scale) : scale(scale) {}

    color value(double u, double v, const point3& p) const override {
        return color(.5, .5, .5) * (1 + std::sin(scale * p.z() + 10 * noise.turb(p, 7)));
    }

    double scale_value() const { return scale; }
    const perlin& noise_data() const { return noise; }

  private:
    perlin noise;
    double scale;
};

#endif