# compressed_image_transport

`compressed_image_transport` is a plugin package for [image_transport](https://docs.ros.org/en/rolling/p/image_transport/).
It enables any node that uses `image_transport` to publish and subscribe to compressed images, without changing its code.

It provides the `compressed` transport, which sends every image as a JPEG, PNG or TIFF file.
For depth images use `compressed_depth_image_transport` instead.

## Usage

Nodes that publish with `image_transport` advertise the `compressed` topic automatically when this package is installed:

```console
$ ros2 topic list
/camera/image_raw
/camera/image_raw/compressed
```

To subscribe to it, select the `compressed` transport in a node that subscribes with `image_transport`, or decode the images with the `republish` node:

```console
$ ros2 run image_transport republish --ros-args \
    -p in_transport:=compressed -p out_transport:=raw \
    -r in/compressed:=/camera/image_raw/compressed \
    -r out:=/camera/image_decoded
```

## ROS API

In the names of the parameters, the `/` characters of the base topic are replaced by `.`, for example `camera.image_raw.compressed.format`.
The parameters can be changed at runtime.

### Publisher plugin

#### Published topics

- `<base_topic>/compressed` ([sensor_msgs/msg/CompressedImage](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/CompressedImage.html)): the encoded image.

#### Parameters

- `<base_topic>.compressed.format` (`string`, default: `jpeg`): Compression format: `jpeg`, `png` or `tiff`.
- `<base_topic>.compressed.jpeg_quality` (`int`, default: `95`): JPEG quality, in the range [1, 100].
- `<base_topic>.compressed.jpeg_compress_bayer` (`bool`, default: `false`): Compress Bayer images with JPEG without converting them to grayscale first.
- `<base_topic>.compressed.png_level` (`int`, default: `3`): PNG compression level, in the range [0, 9].
- `<base_topic>.compressed.tiff.res_unit` (`string`, default: `inch`): Resolution unit stored in the TIFF file: `none`, `inch` or `centimeter`.
- `<base_topic>.compressed.tiff.xdpi` (`int`, default: `-1`): Horizontal resolution stored in the TIFF file.
- `<base_topic>.compressed.tiff.ydpi` (`int`, default: `-1`): Vertical resolution stored in the TIFF file.

### Subscriber plugin

#### Subscribed topics

- `<base_topic>/compressed` ([sensor_msgs/msg/CompressedImage](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/CompressedImage.html)): the encoded image.

#### Parameters

- `<base_topic>.compressed.mode` (`string`, default: `unchanged`): How the image is decoded by OpenCV: `unchanged`, `gray` (convert to a single channel) or `color` (convert to three channels).

## Documentation

The full documentation, including a tutorial and the C++ API reference, is in the [doc](https://github.com/ros-perception/image_transport_plugins/tree/rolling/compressed_image_transport/doc) directory, and it is published at [docs.ros.org](https://docs.ros.org/en/rolling/p/compressed_image_transport/).

## Overview

`compressed_image_transport` is a plugin package for
[image_transport](https://index.ros.org/p/image_transport). It enables
any node using `image_transport` classes to publish and subscribe to
compressed image topics. Compression format (JPEG or PNG) and quality
can be changed on the fly.

**`'Before reading this page, make sure you understand the [[https://index.ros.org/p/image_transport|image_transport]] package`**'

## Tutorials

See [Tutorials](https://index.ros.org/p/image_transport) for general
instruction on using `image_transport`. `compressed_image_transport`
is featured in the `image_transport` tutorial
[Examining the Simple Image Publisher and Subscriber](https://index.ros.org/p/image_transport).

## ROS API

### Publisher plugin

#### Published Topics

- `<base_topic>/compressed`
  ([sensor_msgs/msg/CompressedImage](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/CompressedImage.html)):
  Compressed transport subtopic.

{

}}}}



```wiki

{
```

}



```
{#!wiki version noetic_and_newer

==== Parameters ====

===== Reconfigurable parameters =====

Starting in Diamondback, all publisher parameters are dynamically reconfigurable per-topic. See [[dynamic_reconfigure]] for details on dynamically reconfigurable parameters.

 * {{{<base_topic>/compressed/format
```

 (`string`, default: `jpeg`): Compression format
to use, "jpeg" or "png".

- `<base_topic>/compressed/jpeg_quality` (`int`, default: `80`): JPEG
  quality percentile, in the range \[1, 100\]. Lower values trade image
  quality for space savings.
- `<base_topic>/compressed/jpeg_progressive` (`bool`, default: `False`):
  Enable compression to progressive JPEG.
- `<base_topic>/compressed/jpeg_optimize` (`bool`, default: `False`):
  Enable JPEG compress optimization.
- `<base_topic>/compressed/jpeg_restart_interval` (`int`, default: `0`):
  JPEG restart interval in the range of \[0, 65535\].
- `<base_topic>/compressed/png_level` (`int`, default: `9`): PNG
  compression level, in the range \[1, 9\]. Higher values trade
  computation time for space savings.

}}}}

}}}

### Subscriber plugin

#### Subscribed Topics

- `<base_topic>/compressed`
  ([sensor_msgs/msg/CompressedImage](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/CompressedImage.html)):
  Compressed transport subtopic.

## Publishing compressed images directly

Some cameras (particularly webcams) output their image data already in
JPEG format. When writing a driver for such a camera, a quick and dirty
approach is to simply copy the JPEG data into a
[sensor_msgs/msg/CompressedImage](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/CompressedImage.html)
message and publish it on a topic of the form `image_raw/compressed`.
Then any ROS node using
[image_transport](https://index.ros.org/p/image_transport) can subscribe
to `image_raw` with transport `compressed`, just as if
`image_transport` were used on the publisher side. Of course, the
other transport topics (including `image_raw` itself) will not be
available.

## Tutorials

See [Tutorials](https://index.ros.org/p/image_transport) for general
instruction on using `image_transport`. `compressed_image_transport`
is specifically featured in the `image_transport` tutorial
[Examining the Simple Image Publisher and Subscriber](https://index.ros.org/p/image_transport).
