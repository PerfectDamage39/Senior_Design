"""
Code for Operator Display
"""
# The text above describes the file; Python ignores it when running.


# Defining all colors used for display (Red, Green, Blue, each 0-255)
Background = (215, 218,222)     # Grey Background Color
Panel = (236, 238, 240)    # White Panel Color
Border = (40, 70, 100)   # Dark Blue-Grey Panel Border Color
Normal_Text = (25, 30, 38) # Normal Text Color (near-black)
Smaller_Text = (85, 92, 102) # Smaller Text Color (dark grey)
Camera_Text = (255, 210, 74) # Yellow Camera Text (also the crosshairs)
Forward_Thrust = (0, 100, 160) # Blue Forward Thrust
Reverse_Thrust = (170, 75, 0) # Orange Reverse Thrust
Black = (0, 0, 0) # Black Background Color (behind the camera video)

# Display Dimensions (pixels)
h_top_bar = 35  # Height for top of display
h_bottom_bar = 45   # Height for bottom of display
margin = 10     # Width of margin between display items


class OperatorDisplay:  # Everything needed to draw the operator display; fly.py creates one and calls draw() every frame

    # Calls in variables from fly.py
    def __init__(self, pg, cfg, viz, front=None, down=None):  # Runs once, when fly.py creates the display

        # Sets a variable for the pygame library
        self.pg = pg  # Keep pygame so draw() can use it

        # Sets a variable for the 3D model
        self.viz = viz  # The 3-D view (rcsv/viz.py)

        # Sets a variable for the front and down cameras
        self.front = front  # The front camera (or None)
        self.down = down    # The down camera (or None)

        # The arm panel (side view of the sub + arm with the live CG / CB, and the numbers)
        from .arm_view import ArmPanel  # rcsv/arm_view.py
        self.arm_panel = ArmPanel(pg, cfg)  # Draws the side view and numbers
        self.show_arm = True  # C key in fly.py hides / shows the arm panel (hidden = full-height front camera)

        # Font types and sizes
        self.font_large = pg.font.SysFont("helvetica,arial,dejavusans", 18, bold=True)  # Big bold font: title and roll/pitch
        self.font_med = pg.font.SysFont("helvetica,arial,dejavusans", 14)    # Normal font
        self.font_small = pg.font.SysFont("helvetica,arial,dejavusans", 12)  # Small font: labels and help


    # Drawing the display out
    def draw(self, st):  # fly.py calls this every frame; st is a dictionary with the sub's current state

        # Getting Length & Width of Display
        W, H = self.pg.display.get_surface().get_size() # Retrieves window height and width

        # Adding Background Color
        self.pg.display.get_surface().fill(Background) # Adds background color to window

        # Front Camera
        main_top = h_top_bar + margin   # Defines the top of the main screen
        h_main = H - h_top_bar - 2*margin - h_bottom_bar # Defines the total height of the main screen
        w_front_cam = int(W*0.7) - margin # Defines the total width of the front camera display

        # Arm panel: a row under the front camera (side view on the left, numbers on the right)
        arm_on = self.show_arm and st.get("arm") is not None  # Only if it's switched on and fly.py sent the arm
        h_arm = max(220, int(h_main * 0.37)) if arm_on else 0  # Height of that row
        h_front_cam = h_main - (h_arm + margin if arm_on else 0)  # The front camera gets the rest
        arm_top = main_top + h_front_cam + margin  # Top of the arm row
        w_info = max(330, int(w_front_cam * 0.40))  # Width of the numbers panel
        side_size = (margin, arm_top, w_front_cam - w_info - margin, h_arm)  # Side view (left, top, width, height)
        info_size = (w_front_cam - w_info + margin, arm_top, w_info, h_arm)  # Numbers panel

        # Front camera size
        front_cam_size = (margin, main_top, w_front_cam, h_front_cam)  # (left, top, width, height)

        # Bottom Camera
        main_right = 2*margin + w_front_cam # Defines the right side of the main screen
        w_down_cam = W - main_right - margin # Defines total width of the down camera display
        h_down_cam = int(w_down_cam * 9/16) # Defines the height of the bottom camera display (16:9 shape)

        # Bottom camera size
        down_cam_size = (main_right, main_top, w_down_cam, h_down_cam)  # (left, top, width, height)

        # 3D Model
        model_top = main_top + h_down_cam + margin  # Top of the 3-D view, below the down camera
        h_model = int((h_main - h_down_cam - margin) * 0.5)  # The 3-D view gets half of the space left

        # 3D Model Size
        model_size = (main_right, model_top, w_down_cam, h_model)  # (left, top, width, height)

        # Thrust Panel
        thrust_panel_top = model_top + h_model + margin  # Top of the thruster panel, below the 3-D view
        h_thrust_panel = 90  # Thruster panel height

        # Status Panel
        status_top = thrust_panel_top + h_thrust_panel + margin  # Top of the status panel, below the thrusters
        h_status = main_top + h_main - status_top  # The status panel fills the rest

        # Bottom Bar
        bottom_bar_top = H - h_bottom_bar  # Top of the bottom bar


        # ---- Making Top Bar Display ----
        # Top Bar Background Fill
        self.pg.draw.rect(self.pg.display.get_surface(), Panel, (0, 0, W, h_top_bar)) # Top Bar Background

        # RCSV Text for Top Bar Display
        image = self.font_large.render("RCSV", True, Normal_Text)   # Making RCSV Text
        self.pg.display.get_surface().blit(image, (12, 7))  # Placement of RCSV Text

        # Mode Text for Top Bar Display
        pos = 12 + image.get_width() + 24  # Postion for Mode Text
        image = self.font_med.render("Mode: " + st.get("mode", "?"), True, Normal_Text)     # Making Mode Text
        self.pg.display.get_surface().blit(image, (pos,9))  # Placement of Mode Text

        # Thruster Text for Top Bar Display
        pos = pos + image.get_width() + 24  # Position for Thruster Text
        image = self.font_med.render("THRUSTERS ENABLED" if st.get("armed") else "THRUSTERS DISABLED", True, Normal_Text) # Making Thruster Text
        self.pg.display.get_surface().blit(image, (pos, 9)) # Placement of Thruster Text

        # Front Camera Display
        x, y, w, h = front_cam_size  # Unpack the front camera panel's position and size
        center_x = x + w/2  # Middle of the panel, left to right
        center_y = y + h/2  # Middle of the panel, top to bottom

        # Adding panel background color
        self.pg.draw.rect(self.pg.display.get_surface(), Black, front_cam_size)  # Black behind the video


        # ---- Making the Front Camera Display ----
        if self.front:  # If there is a front camera...
            if self.front.enabled:  # ...and it's turned on...
                frame, age, count = self.front.latest()  # ...get its newest video frame (age and count aren't used)

                if frame is not None:  # If a frame has arrived, show it (otherwise the panel stays black)

                    h_frame, w_frame = frame.shape[:2]  # Frame's height and width in pixels

                    # Adding Each Frame Into the Display Image
                    image = self.pg.image.frombuffer(frame.tobytes(), (w_frame, h_frame), "RGB")  # Turn the frame's pixel numbers into a picture

                    # Calculating Size for Camera Display
                    w_scale = w/ w_frame  # How much to shrink/stretch so the width fits
                    h_scale = h / h_frame  # How much to shrink/stretch so the height fits

                    if w_scale < h_scale:  # Use the smaller of the two, so it fits both ways
                        scale = w_scale  # Width is the tighter fit
                    else:  # Otherwise...
                        scale = h_scale  # ...height is the tighter fit

                    # Resizing the Camera Display
                    image = self.pg.transform.smoothscale(image, (int(w_frame*scale), int(h_frame*scale)))  # Resize the picture

                    # Adding Image to Display
                    self.pg.display.get_surface().blit(image, (x+ (w - image.get_width()) / 2, y+ (h - image.get_height()) / 2))  # Put it in the middle of the panel

        # Making Crosshair for Camera Display
        self.pg.draw.line(self.pg.display.get_surface(), Camera_Text, (center_x - 40, center_y), (center_x + 40, center_y), 2) # horizontal line
        self.pg.draw.line(self.pg.display.get_surface(), Camera_Text, (center_x, center_y - 40), (center_x, center_y + 40), 2) # vertical line

        # Making Roll and Pitch Text to Display
        roll = st["eul"][0] * 180 / 3.14159     # Roll in degrees
        pitch = st["eul"][1] * 180 / 3.14159    # Pitch in degrees

        image = self.font_large.render(f"Roll: {roll:+.1f}°    Pitch: {pitch:+.1f}°", True, Camera_Text)  # Making Roll and Pitch Text

        # Adding Roll and Pitch Text to display
        self.pg.display.get_surface().blit(image, (x+12, y+h - 30))  # Bottom-left corner of the panel

        # Making Front Label for Display
        image = self.font_med.render("Front", True, Camera_Text)  # Making the "Front" label

        # Adding Front Label to display
        self.pg.display.get_surface().blit(image, (x+10, y+8))  # Top-left corner of the panel

        # Creates a border around the camera display
        self.pg.draw.rect(self.pg.display.get_surface(), Border, front_cam_size, 1)  # 1-pixel outline


        # Bottom Camera Display
        x, y, w, h = down_cam_size  # Unpack the down camera panel's position and size
        center_x = x + w/2  # Middle of the panel, left to right
        center_y = y + h/2  # Middle of the panel, top to bottom

        # Add panel background color
        self.pg.draw.rect(self.pg.display.get_surface(), Black, down_cam_size)  # Black behind the video

        # ---- Making the Bottom Camera Display ----
        if self.down:  # If there is a down camera...
            if self.down.enabled:  # ...and it's turned on...
                frame, age, count = self.down.latest()  # ...get its newest video frame
            
                if frame is not None:  # If a frame has arrived, show it
            
                    h_frame, w_frame = frame.shape[:2]  # Frame's height and width in pixels
            
                    # Adding Each Frame Into the Display Image
                    image = self.pg.image.frombuffer(frame.tobytes(), (w_frame, h_frame), "RGB")  # Turn the frame into a picture
            
                    # Calculating Size for Camera Display
                    w_scale = w/ w_frame  # Shrink/stretch for the width
                    h_scale = h / h_frame  # Shrink/stretch for the height
            
                    if w_scale < h_scale:  # Use the smaller of the two
                        scale = w_scale  # Width is the tighter fit
                    else:  # Otherwise...
                        scale = h_scale  # ...height is the tighter fit
            
                    # Resizing the Camera Display
                    image = self.pg.transform.smoothscale(image, (int(w_frame*scale), int(h_frame*scale)))  # Resize the picture
            
                    # Adding Image to Display
                    self.pg.display.get_surface().blit(image, (x+ (w - image.get_width()) / 2, y+ (h - image.get_height()) / 2))  # Put it in the middle
                                    
        # Making FWD Label for Display
        image = self.font_small.render("^ FWD", True, Camera_Text)  # Marker showing which way is forward

        # Adding FWD Laebl to display
        self.pg.display.get_surface().blit(image, (center_x - image.get_width() / 2, y + 20 - image.get_height() / 2))  # Near the top middle
            
        # Making Down Label for Display
        image = self.font_med.render("Down", True, Camera_Text)  # Making the "Down" label
            
        # Adding Down Label to display
        self.pg.display.get_surface().blit(image, (x+10, y+8))  # Top-left corner of the panel

        # Making Crosshair for Camers Display
        self.pg.draw.line(self.pg.display.get_surface(), Camera_Text, (center_x - 15, center_y), (center_x + 15, center_y), 2)  # horizontal line
        self.pg.draw.line(self.pg.display.get_surface(), Camera_Text, (center_x, center_y - 15), (center_x, center_y + 15), 2)  # vertical line
            
        # Creates a border around the camera display
        self.pg.draw.rect(self.pg.display.get_surface(), Border, down_cam_size, 1)  # 1-pixel outline


        # ---- Arm Panel (side view + numbers) ----
        if arm_on:  # If the arm panel is showing...
            self.arm_panel.draw_side(self.pg.display.get_surface(), side_size, st["arm"], st.get("mass"))  # ...the side view
            self.arm_panel.draw_info(self.pg.display.get_surface(), info_size, st["arm"], st.get("mass"))  # ...and the numbers


        # ---- 3D Model Display ----
        # Calling in fuction
        self.viz.draw_scene(self.pg.display.get_surface(), model_size, st["eul"], st["pos"], st["motors"], st.get("load_body"))  # Draw the 3-D sub in its panel

        # Making the 3D View Label
        image = self.font_small.render("3-D VIEW", True, Smaller_Text)  # Making the label

        # Adding the 3D View Label to the display
        self.pg.display.get_surface().blit(image, (main_right + 8, model_top + 6))  # Top-left corner of the 3-D view

        # Creates a border around the 3D Model Display
        self.pg.draw.rect(self.pg.display.get_surface(), Border, model_size, 1)  # 1-pixel outline


        # ---- Thruster Display ----
        self.pg.draw.rect(self.pg.display.get_surface(), Panel, (main_right, thrust_panel_top, w_down_cam, h_thrust_panel))  # Panel background

        # Making Thruster Text for Display
        image = self.font_small.render("THRUSTERS (up = forward, down = reverse)", True, Smaller_Text)  # Panel title

        # Adding Thruster text to display
        self.pg.display.get_surface().blit(image, (main_right + 8, thrust_panel_top + 5))  # Top-left of the panel

        # Setting up gaps for each thruster display
        space = (w_down_cam - 16) / 8  # Width of each thruster's slot
        space_w = space - 10  # Width of each bar (leaves a gap)
        space_half_h = (h_thrust_panel - 40) /2  # Height of a full-power bar above or below the zero line

        # Defining position for zero thrust
        pos_zero = thrust_panel_top + 22 + space_half_h  # y of the zero line

        # Adding line at zero thrust position
        self.pg.draw.line(self.pg.display.get_surface(), Smaller_Text, (main_right + 8, pos_zero), (main_right + w_down_cam - 8, pos_zero), 1)  # The zero line

        # Creating a display for the power produced by each thruster
        for i in range(8):  # Once for each thruster
            bx = main_right + 8 + i*space + 5  # Left edge of this bar

            # Converts power to a number between -1 and 1
            power = max(-1.0, min(1.0, float(st["motors"][i])))  # This thruster's power, kept between -1 and +1

            # Creates outline for the power range
            self.pg.draw.rect(self.pg.display.get_surface(), Border, (bx, pos_zero - space_half_h, space_w, 2*space_half_h), 1)  # Empty outline

            # Defining how much of the display range is filled
            bar_h = abs(power) * space_half_h  # How tall the filled part is

            # Filling in the space and adding it to the display for each thruster
            if power > 0:  # Pushing forward...
                self.pg.draw.rect(self.pg.display.get_surface(), Forward_Thrust, (bx, pos_zero - bar_h, space_w, bar_h))  # ...fill blue upward

            elif power < 0:  # Pushing in reverse...
                self.pg.draw.rect(self.pg.display.get_surface(), Reverse_Thrust, (bx, pos_zero, space_w, bar_h))  # ...fill orange downward

            # Making Label for T1 through T8 Displays
            image = self.font_small.render(f"T{i+1}", True, Normal_Text)  # "T1" ... "T8"

            # Adding to Display
            self.pg.display.get_surface().blit(image, (bx + space_w / 2 - image.get_width() / 2, thrust_panel_top + h_thrust_panel - 10 - image.get_height() / 2))  # Centered under the bar


        # ---- Displaying Status Info ----
        self.pg.draw.rect(self.pg.display.get_surface(), Panel, (main_right, status_top, w_down_cam, h_status))  # Panel background
        for i, (msg, _) in enumerate(st.get("lines", [])):  # Each status line from fly.py comes as (text, warning flag); the flag is ignored

            image = self.font_med.render(msg, True, Normal_Text)  # Make the text
            self.pg.display.get_surface().blit(image, (main_right + 10, status_top + 8 + 19 * i))  # Each line 19 pixels below the one before


        # ---- Displaying Key Commands ----
        self.pg.draw.rect(self.pg.display.get_surface(), Panel, (0, bottom_bar_top, W, h_bottom_bar))  # Bottom bar background

        for i, msg in enumerate(st.get("help", [])):  # Each help line from fly.py
            image = self.font_small.render(msg, True, Smaller_Text)  # Make the text
            self.pg.display.get_surface().blit(image, (12, bottom_bar_top + 5 + 18 * i))  # Each line 18 pixels below the one before

        self.pg.display.flip()  # Show the finished frame
