# Ball-Balancing-Stewart-Platfrom
A 3-DoF Stewart Platfrom which tries to never let the ball fall off its surface

Update (Nov 26, 2026): 
The bot moving in right direction while trying to balance the ball, but there is some issue of the fluctuating frame rate using Rpi cam and 8GB Rpi5.
It suddenly drops to less than 1fps which delays the response of the  bot and the ball falls down before the next move is made by the bot. 
To improve this further, added a boundary at the edge of platform to see if that helps it balance it, but it was not that useful. 
The ball detection code needs to be improved, beacuse that might be the actual issue and not the hardware. 

Controller used:
Right now it just used PD controller

Project Status:
It is still in works, until the ball is successfully balanced.

Files in this repo:
mircocontroller code
ball detection code

Working demo: 
https://drive.google.com/drive/folders/1hiTZdbOdNVuxt_DCvuuUeU9O2x65XBCp?usp=sharing
