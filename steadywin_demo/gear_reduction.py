import odrive

def main():
    print("[INFO] Verbinde mit Motor...")
    odrv0 = odrive.find_any()
    
    print("\n[suche] Verfügbare Encoder-Attribute in axis0:")
    for attr in dir(odrv0.axis0):
        if 'enc' in attr.lower():
            print(f"  -> axis0.{attr}")

if __name__ == "__main__":
    main()