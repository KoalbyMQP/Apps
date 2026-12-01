import cv2
import depthai as dai

from simulation.chess import main


class MachineVision:
    """
    machine_vision.py

    Purpose: Implement basic Oak-D lite camera and machine vision functionality for the robot.
    """

# Class Attributes =====================================================================================================

# Constructor ==========================================================================================================

    def __init__(self):
        """
        Constructor: Initialize machine vision system object for Oak-D Lite Camera.

        :param: None
        """
        pass

# Functions ============================================================================================================

    def activate_camera(self):
        """
        Summary: Activate camera for Oak-D Lite Camera.

        :param: None
        """
        # Create the DepthAI pipeline
        with dai.Pipeline() as pipeline:
            # Build the RGB camera node (CAM_A is the center color camera on OAK-D Lite)
            cam_rgb = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)

            # Request a 640x480 BGR output stream for OpenCV
            rgb_out = cam_rgb.requestOutput((1080, 720), type=dai.ImgFrame.Type.BGR888p)
            q_rgb = rgb_out.createOutputQueue()

            # Start the pipeline on the OAK-D Lite
            pipeline.start()
            print("Streaming... Press 'q' in the video window to exit.")

            while pipeline.isRunning():
                if q_rgb.has():
                    frame = q_rgb.get().getCvFrame()
                    cv2.imshow("OAK-D Lite RGB", frame)

                # Exit when 'q' is pressed
                if cv2.waitKey(1) == ord('q'):
                    break

        cv2.destroyAllWindows()

# Main =================================================================================================================


def main():

    # Test
    mv = MachineVision()
    mv.activate_camera()

if __name__ == '__main__':
    main()