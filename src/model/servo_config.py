from src.model.custom_types.index import LegPart
from src.model.custom_types.index import LegPosition

LEG_OFFSETS = {
    LegPosition.FL: { 
        LegPart.SHOULDER: 0, 
        LegPart.ELBOW: 0,    
        LegPart.HIP: 0      
    },
    LegPosition.FR: { 
        LegPart.SHOULDER: 0,
        LegPart.ELBOW: +0,
        LegPart.HIP: 0
    },
    LegPosition.BL: {
        LegPart.SHOULDER: -0,
        LegPart.ELBOW: 0,
        LegPart.HIP: 0
    },
    LegPosition.BR: { 
        LegPart.SHOULDER: 0,
        LegPart.ELBOW: 0,   
        LegPart.HIP: 0
    },
}
