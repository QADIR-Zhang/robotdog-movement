import uvicorn

from src.gateways.ServerGateway import ServerGateway
from src.model.Robotdog import Robotdog
from src.utils.ConfigHelper import ConfigHelper
httpPort = 8000
robotdog = Robotdog()

gateway = ServerGateway(robotdog, httpPort=httpPort)
app = gateway.get_app()

if __name__ == "__main__":
    uvicorn.run(app, host="0.0.0.0", port=httpPort)