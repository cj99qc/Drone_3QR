# From a pixel to the yard

OpenCV stores the converted BGR image as rows of pixels. Column u increases rightward and row v downward. Ubuntu OpenCV here lacks QUIRC. ZBar decodes the grayscale image and returns QR polygons. OpenCV marks their mean and corners in orange. A missing ID, a jump of 15 cm or an interval of 150 ms breaks the streak.

CameraInfo supplies focal lengths and principal point. Multiplying [u,v,1] by inverse K removes the centre offset and divides by focal length. For the +90 degree pitch mount the optical axes right, down and forward map to body -Y, -X and -Z. The normalized xyzw quaternion gives the body-to-world rotation R. It rotates both the ray and the mount offset [0,0,-0.08].

For origin o and direction d, solve o_z + t d_z = 0.51 for positive t. The sticker is 1 cm above the crate top. Report z = 0.25 for the centre. Example with level pose at (0,0,2.59), focal lengths 500 and centre (320,240), pixel (420,190) gives ray (0.2,-0.1,1), body direction (0.1,-0.2,-1) and a 2 m drop. The resulting XY is (0.2,-0.4). The evaluator checks both axis errors separately and records their Euclidean length.
