use zed_sdk::{Camera,  Mat, OpenOptions, Resolution, ResolutionPreset, Rgba8, RuntimeParameters, Point3Color};
use std::{fs::File, io::Write};
use std::io::BufWriter;
use anyhow::Error;
use image::{RgbaImage};

use crate::data_types::{pointcloud::PointCloud, intrinsic_info::IntrinsicInfo};

///The zed camera data
pub struct ZedCamera{
    ///The connected camera device
    camera : Camera,
    ///Resolution of the streams
    resolution : Resolution,
    ///The runtime config
    runtime : RuntimeParameters,

    ///The image frame
    image_frame :  Mat::<Rgba8>,

    ///The depth frame
    depth_frame : Mat::<Point3Color>
}

//Define that the zed camera is safe to be shared amongst threads (as we only access each camera once)
unsafe impl Send for ZedCamera {}

impl ZedCamera{

    ///Connect to a zed camera and store the required info
    pub fn connect(id : i32) -> Result<ZedCamera, zed_sdk::Error>{

        //Set the options to match those of the realsense camera
        let options = OpenOptions::default()
        .camera_device_id(id)
        .resolution(ResolutionPreset::Hd1080)
        .depth_mode(zed_sdk::DepthMode::Quality)
        .coordinate_unit(zed_sdk::Unit::Meter)
        .coordinate_system(zed_sdk::CoordinateSystem::Image)
        .depth_range_m(Option::from(0.0), 1.0)
        .fps(10);


        let mut camera = Camera::open(options)?;
        let resolution = camera.resolution()?;
        let runtime = RuntimeParameters::default();


        // The first few frames after open can be empty, so grab a handful just to clear it
        match camera.grab(&runtime) {
            Ok(_) => println!("Zed test frame acquired"),
            Err(e) => println!("Frame acquisition failed: {:?}", e),
        }


        let image_frame =  Mat::<Rgba8>::new_cpu(resolution)?;
        let depth_frame =  Mat::<Point3Color>::new_cpu(resolution)?;
        Ok(
            ZedCamera {camera, resolution, runtime, image_frame, depth_frame}
        )
    }

    ///Capture an image from the then save it to the desired filepath
    /// Left determines which lens the image is grabbed from
    pub fn save_image(&mut self, fp : String, left : bool) -> Result<String, anyhow::Error>{
        

        
        //Grab the latest frame
        self.camera.grab(&self.runtime)?;

        //Extract the correct lens side
        if left{
            self.camera.retrieve_left(&mut self.image_frame)?;
        }else{
            self.camera.retrieve_right(&mut self.image_frame)?;
        }

        //Create an immutable view of the colour frame
        let frame_view = self.image_frame.view()?;

        let mut image = RgbaImage::from_raw(frame_view.width() as u32, frame_view.height() as u32, frame_view.as_padded_bytes().to_vec()).unwrap();

        //Swap zed BGRA to RGBA - this is a bug with zed_sdk
        for px in image.pixels_mut() {
            px.0.swap(0, 2);
        }     
        
        let fp = format!("{}.png", fp);

        image.save(&fp)?;

        Ok(fp)

    }


    ///Report the intrinsic information of the connect ZED camera
    ///Left determines if it is from the left or the right lens
    pub fn get_intrinsics(&self, left : bool) ->Result<IntrinsicInfo, anyhow::Error>{
        let cali_params = self.camera.calibration_parameters(false)?;

        let cali_params = if left{
            cali_params.left_cam
        }else{
            cali_params.right_cam
        };       


        Ok( IntrinsicInfo::create(
                cali_params.fx,
                cali_params.fy,
                cali_params.cx,
                cali_params.cy,
                0.0
        ))
    }

    //Get the latest pointcloud from the zed camera
    pub fn get_depth_pnts(&mut self, grab : bool) -> Result<PointCloud, anyhow::Error>{
        

        //Grab the latest frame
        if grab{
            self.camera.grab(&self.runtime)?;
        }
        //Get the point map - zed_sdk crate cant access retrieve_xyz...
        self.camera.retrieve_xyzrgba(&mut self.depth_frame)?;

        //view the point set
        let view = self.depth_frame.view()?;

        for (u, v) in [(1428, 708), (964, 742), (1356, 295)] {
    if let Some(p) = view.rows().flatten().nth(v * view.width() as usize + u) {
        println!("({u}, {v}): {:.3} {:.3} {:.3}", p.x, p.y, p.z);
    }
}

        //Convert to the rustgeomapping pointtype
        let vertices : Vec<[f32; 3]> = view.rows()
        .flatten() //collect every row
        .filter_map(|pnt| { //Check every point to make sure it is valid
                            let v = [pnt.x, pnt.y, pnt.z];
                            v.iter().all(|c| c.is_finite()).then_some(v) //Only keep if valid
                        })
        .collect();


        PointCloud::create_from_iter(vertices)
    }

    ///Calculate the relative pos from the acceleration and timestamp information
    pub fn get_rel_pos(&mut self, grab : bool) -> Result<[f32;3], anyhow::Error>{

        if grab{
            self.camera.grab(&self.runtime)?;
        }

        let cam_trans = self.camera.camera_imu_transform()?;

        let translation = cam_trans.translation;

        return Ok([translation.x, translation.y, translation.y])
        
    }

}